#!/usr/bin/env python3
"""
NEXA-SoC | nexa_vision_check.py
------------------------------------------------------------------------------
Regression + mutation check for the Vision Accelerator IP v2.0 (Icarus Verilog).

  python3 nexa_vision_check.py run
  python3 nexa_vision_check.py mutate
"""
import argparse
import concurrent.futures
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
from pathlib import Path

HERE        = Path(__file__).resolve().parent
ROOT        = HERE.parents[2]
TB          = ROOT / "ip/nexa_vision/tb/tb_nexa_vision.v"
BUILD       = HERE / "build"
SIM_TIMEOUT = 120

FILES = [
    ROOT / "ip/nexa_bus/nexa_axi/rtl/nexa_axi_regif.v",
    ROOT / "ip/nexa_common/rtl/nexa_ram_sdp.v",
    ROOT / "ip/nexa_common/rtl/nexa_seq_mul.v",
    ROOT / "ip/nexa_common/rtl/nexa_seq_div.v",
    ROOT / "ip/nexa_vision/rtl/nexa_vision_axi_m.v",
    ROOT / "ip/nexa_vision/rtl/nexa_vision_flow.v",
    ROOT / "ip/nexa_vision/rtl/nexa_vision_marker.v",
    ROOT / "ip/nexa_vision/rtl/nexa_vision_top.v",
]
INC = [ROOT / "ip/nexa_common/rtl"]

MUTATIONS = [
    ("M01", "4KB boundary split check broken in AXI master", "nexa_vision_axi_m.v",
     "if (rplan > {11'd0, rwords_4k}) rplan = {11'd0, rwords_4k};",
     "if (1'b0)                      rplan = {11'd0, rwords_4k};"),
    ("M02", "AXI RRESP error ignored", "nexa_vision_axi_m.v",
     "if (m_rresp != 2'b00) err_o <= 1'b1;",
     "if (1'b0) err_o <= 1'b1;"),
    ("M03", "Flow skips byte-alignment skip check on row unpack", "nexa_vision_flow.v",
     "wire pix_accept_w = unpack_busy_q &&\n                        (byte_pos_q >= {{(SW_W-1){1'b0}}, skip_q}) &&",
     "wire pix_accept_w = unpack_busy_q &&\n                        1'b1 &&"),
    ("M04", "Flow tie-breaker ignores smaller motion magnitude", "nexa_vision_flow.v",
     "((sad_acc_q == min_sad_o) && (mag_w < best_mag_q));",
     "1'b0;"),
    ("M05", "Flow row stride increment misses +2*sr", "nexa_vision_flow.v",
     "prev_raddr_q <= prev_raddr_q + {{(SEARCH_AW-1){1'b0}}, 1'b1} +\n                                        {{(SEARCH_AW-SW_W){1'b0}}, sr_x2_w};",
     "prev_raddr_q <= prev_raddr_q + {{(SEARCH_AW-1){1'b0}}, 1'b1};"),
    ("M06", "Flow sub-pixel negation sign flipped", "nexa_vision_flow.v",
     "wire [15:0] frac_s16   = sub_neg_q ? (-{11'd0, quo_clamped}) : {11'd0, quo_clamped};",
     "wire [15:0] frac_s16   = {11'd0, quo_clamped};"),
    ("M07", "Marker ignores POLARITY flag", "nexa_vision_marker.v",
     "band_en_i ? ((p0 >= thresh_i) && (p0 <= thresh2_i)) : (polarity_i ? (p0 >= thresh_i) : (p0 <= thresh_i))",
     "(p0 <= thresh_i)"),
    ("M08", "Marker ROI X mask bypassed", "nexa_vision_marker.v",
     "!roi_active_q || ((x_q >= roi_x_i) && (x_q < roi_x_end))",
     "1'b1"),
    ("M09", "Marker MIN_AREA check omitted", "nexa_vision_marker.v",
     "found_o     <= (area_o >= {{(AREA_W-16){1'b0}}, min_area_i});",
     "found_o     <= 1'b1;"),
    ("M10", "Top config check ignores bad alignment/bounds", "nexa_vision_top.v",
     "wire cfg_bad = mode_bad || frame_bad || flow_bad || marker_bad;",
     "wire cfg_bad = 1'b0;"),
    ("M11", "Top MODE=2 does not chain to marker", "nexa_vision_top.v",
     "if (mode_q == MODE_BOTH) begin",
     "if (1'b0) begin"),
    ("M12", "Top unlocks config registers while BUSY", "nexa_vision_top.v",
     "A_FRAME_DIM:     if (!busy_w) frame_dim_q     <= merge_wstrb(frame_dim_q,     reg_wdata, reg_wstrb);",
     "A_FRAME_DIM:     frame_dim_q     <= merge_wstrb(frame_dim_q,     reg_wdata, reg_wstrb);"),
]


class SetupError(Exception):
    pass


def need_tools():
    for t in ("iverilog", "vvp"):
        if shutil.which(t) is None:
            raise SetupError("%r not found in PATH" % t)


def simulate(files, inc, work):
    work.mkdir(parents=True, exist_ok=True)
    vvp = work / "sim.vvp"
    cmd = ["iverilog", "-g2005", "-o", str(vvp)]
    for d in inc:
        cmd += ["-I", str(d)]
    cmd += [str(f) for f in files] + [str(TB)]
    c = subprocess.run(cmd, capture_output=True, text=True)
    if c.returncode != 0:
        return "COMPILE", c.stdout + c.stderr
    try:
        r = subprocess.run(["vvp", "-n", str(vvp)], capture_output=True, text=True, timeout=SIM_TIMEOUT)
    except subprocess.TimeoutExpired:
        return "TIMEOUT", ""
    return "OK", r.stdout + r.stderr


def verdict(status, out):
    if status != "OK":
        return status
    m = re.search(r"TB RESULT: (\S+)", out)
    return "PASS" if (m and m.group(1) == "PASS") else "FAIL"


def cmd_run(args):
    need_tools()
    status, out = simulate(FILES, INC, BUILD)
    v = verdict(status, out)
    if args.verbose or v != "PASS":
        print(out)
    else:
        for line in out.splitlines():
            if line.startswith("T") or "FAIL" in line:
                print(line)
    print("\nRESULT: %s" % v)
    return 0 if v == "PASS" else 1


def run_mutation(mut):
    mid, desc, fname, old, new = mut
    work = Path(tempfile.mkdtemp(prefix="nexa_vision_mut_%s_" % mid))
    try:
        copies, patched = [], False
        for f in FILES:
            dst = work / f.name
            text = f.read_text()
            if f.name == fname:
                if old not in text:
                    return mid, desc, "ERROR", "pattern not found in %s" % fname
                text, patched = text.replace(old, new, 1), True
            dst.write_text(text)
            copies.append(dst)
        if not patched:
            return mid, desc, "ERROR", "%s not in FILES" % fname
        status, out = simulate(copies, [work] + INC, work / "b")
        v = verdict(status, out)
        fails = len(re.findall(r"FAIL", out))
        if v == "PASS":
            return mid, desc, "MISSED", "testbench still passes"
        if v == "COMPILE":
            return mid, desc, "ERROR", "mutant does not compile"
        return mid, desc, "CAUGHT", "%d failing checks" % fails
    finally:
        shutil.rmtree(work, ignore_errors=True)


def cmd_mutate(args):
    muts = MUTATIONS
    if args.list:
        for m in muts:
            print("%s  %-55s (%s)" % (m[0], m[1], m[2]))
        return 0
    if args.only:
        wanted = {w.upper() for w in args.only}
        muts = [m for m in MUTATIONS if m[0] in wanted]
    need_tools()
    print("baseline (unmodified RTL) ... ", end="", flush=True)
    status, out = simulate(FILES, INC, BUILD)
    v = verdict(status, out)
    print(v)
    if v != "PASS":
        return 1
    jobs = args.jobs or os.cpu_count() or 1
    with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as ex:
        results = list(ex.map(run_mutation, muts))
    bad = 0
    print()
    for mid, desc, res, info in results:
        print("%s  %-55s %-7s %s" % (mid, desc, res, info))
        bad += res != "CAUGHT"
    caught = len(results) - bad
    print("\n%d/%d injected bugs caught" % (caught, len(results)))
    return 0 if bad == 0 else 1


def main():
    if hasattr(signal, "SIGPIPE"):
        signal.signal(signal.SIGPIPE, signal.SIG_DFL)
    ap = argparse.ArgumentParser(description="NEXA Vision regression / mutation check")
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("-v", "--verbose", action="store_true")
    r.set_defaults(fn=cmd_run)
    m = sub.add_parser("mutate")
    m.add_argument("--list", action="store_true")
    m.add_argument("--only", nargs="+", metavar="ID")
    m.add_argument("-j", "--jobs", type=int)
    m.set_defaults(fn=cmd_mutate)
    args = ap.parse_args()
    return args.fn(args)


if __name__ == "__main__":
    sys.exit(main())
