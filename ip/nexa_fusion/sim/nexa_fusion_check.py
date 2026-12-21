#!/usr/bin/env python3
"""
NEXA-SoC | nexa_fusion_check.py
------------------------------------------------------------------------------
Regression + mutation check for Sensor Fusion IP (Icarus Verilog).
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
TB          = ROOT / "ip/nexa_fusion/tb/tb_nexa_fusion.v"
BUILD       = HERE / "build"
SIM_TIMEOUT = 120

FILES = [
    ROOT / "ip/nexa_bus/nexa_apb/rtl/nexa_apb_regif.v",
    ROOT / "ip/nexa_fusion/rtl/nexa_fusion.v",
]

MUTATIONS = [
    ("M01", "Gyro bias gbias_q not subtracted", "nexa_fusion.v",
     "gcorr_q[i] <= (gyro_valid_i ? $signed(gyro_data_i[i*16 +: 16]) : gyro_in_q[i]) - gbias_q[i];",
     "gcorr_q[i] <= (gyro_valid_i ? $signed(gyro_data_i[i*16 +: 16]) : gyro_in_q[i]);"),
    ("M02", "Optical-flow gyro derotation sign inverted", "nexa_fusion.v",
     "wire signed [15:0] cur_gflow_w = (ax_q == AX_ZERO) ? -gcorr_q[1] : gcorr_q[0];",
     "wire signed [15:0] cur_gflow_w = (ax_q == AX_ZERO) ? gcorr_q[1] : -gcorr_q[0];"),
    ("M03", "Flow velocity correction skipped on velocity update", "nexa_fusion.v",
     "vel_q[ax_q] <= flow_use_q\n                                     ? sat24({{8{acc_v_q[23]}}, acc_v_q} + prod_shr8[31:0])\n                                     : acc_v_q;",
     "vel_q[ax_q] <= acc_v_q;"),
    ("M04", "Attitude complementary filter update disabled", "nexa_fusion.v",
     "att_q[ax_q[0]] <= sat24({{8{tmp24_q[23]}}, tmp24_q} + prod_shr8[31:0]);",
     "att_q[ax_q[0]] <= cur_att_w;"),
    ("M05", "Altitude Z complementary correction disabled", "nexa_fusion.v",
     "pos_q[ax_q] <= (is_z_ax && alt_use_q)\n                                 ? sat24({{8{tmp24_q[23]}}, tmp24_q} + prod_shr8[31:0])",
     "pos_q[ax_q] <= 1'b0\n                                 ? sat24({{8{tmp24_q[23]}}, tmp24_q} + prod_shr8[31:0])"),
    ("M06", "Config unlocked while BUSY", "nexa_fusion.v",
     "end else if (st_q == S_IDLE) begin",
     "end else begin"),
    ("M07", "Overrun while BUSY not counted", "nexa_fusion.v",
     "if (ovr_ev) begin",
     "if (1'b0) begin"),
    ("M08", "PSLVERR on RO register writes suppressed", "nexa_fusion.v",
     "end else if (vel_ok) begin\n            reg_rdata = {{16{rd_vel_w[15]}}, rd_vel_w};\n            reg_err   = reg_pwrite;",
     "end else if (vel_ok) begin\n            reg_rdata = {{16{rd_vel_w[15]}}, rd_vel_w};\n            reg_err   = 1'b0;"),
]


class SetupError(Exception):
    pass


def need_tools():
    for t in ("iverilog", "vvp"):
        if shutil.which(t) is None:
            raise SetupError("%r not found in PATH" % t)


def simulate(files, work):
    work.mkdir(parents=True, exist_ok=True)
    vvp = work / "sim.vvp"
    cmd = ["iverilog", "-g2005", "-o", str(vvp)] + [str(f) for f in files] + [str(TB)]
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
    status, out = simulate(FILES, BUILD)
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
    work = Path(tempfile.mkdtemp(prefix="nexa_fusion_mut_%s_" % mid))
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
        status, out = simulate(copies, work / "b")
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
    status, out = simulate(FILES, BUILD)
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
    ap = argparse.ArgumentParser(description="NEXA Fusion regression / mutation check")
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
