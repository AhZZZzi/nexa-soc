#!/usr/bin/env python3
"""
NEXA-SoC | nexa_rc_check.py
------------------------------------------------------------------------------
Regression + mutation check for RC Receiver (SBUS / PPM) IP (Icarus Verilog).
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
TB          = ROOT / "ip/nexa_rc/tb/tb_nexa_rc.v"
BUILD       = HERE / "build"
SIM_TIMEOUT = 900

FILES = [
    ROOT / "ip/nexa_common/rtl/nexa_cdc_sync.v",
    ROOT / "ip/nexa_bus/nexa_apb/rtl/nexa_apb_regif.v",
    ROOT / "ip/nexa_rc/rtl/nexa_rc_tick.v",
    ROOT / "ip/nexa_rc/rtl/nexa_rc_sbus.v",
    ROOT / "ip/nexa_rc/rtl/nexa_rc_ppm.v",
    ROOT / "ip/nexa_rc/rtl/nexa_apb_rc.v",
    ROOT / "ip/nexa_rc/rtl/nexa_rc_slot.v",
]

MUTATIONS = [
    ("M01", "SBUS header 0x0F check disabled", "nexa_rc_sbus.v",
     "if (sh_q == 8'h0F) nxt_idx = 5'd1;",
     "if (1'b1) nxt_idx = 5'd1;"),
    ("M02", "SBUS parity / stop error check ignored", "nexa_rc_sbus.v",
     "if (byte_e_q) begin",
     "if (1'b0) begin"),
    ("M03", "SBUS frame restart gap ignored", "nexa_rc_sbus.v",
     "wire [4:0] cur_idx  = gap_i ? 5'd0 : fidx_q;",
     "wire [4:0] cur_idx  = fidx_q;"),
    ("M04", "PPM glitch filter ok_i bypassed", "nexa_rc_ppm.v",
     "wire edge_a = en_i & line_i & ~line_d_q & ok_i;",
     "wire edge_a = en_i & line_i & ~line_d_q;"),
    ("M05", "PPM short frame emits commit instead of error", "nexa_rc_ppm.v",
     "if (full) commit_q <= 1'b1;\n                        else      err_q    <= 1'b1;",
     "if (full) commit_q <= 1'b1;\n                        else      commit_q <= 1'b1;"),
    ("M06", "PPM emits spurious error on initial pre-lock sync gap", "nexa_rc_ppm.v",
     "                    if (lock_q) begin\n                        if (full) commit_q <= 1'b1;",
     "                    if (1'b1) begin\n                        if (full) commit_q <= 1'b1;"),
    ("M07", "Link timeout check ignored (failsafe never triggers)", "nexa_apb_rc.v",
     "wire             link_ok  = en_q & seen_q & (age_q < tout_q);",
     "wire             link_ok  = en_q & seen_q;"),
    ("M08", "PSLVERR on RO register writes suppressed", "nexa_apb_rc.v",
     "reg_err   = ~(hit_rw | hit_ro) | (reg_pwrite & hit_ro);",
     "reg_err   = ~(hit_rw | hit_ro);"),
]


class SetupError(Exception):
    pass


def need_tools():
    if shutil.which("verilator") is not None:
        return "verilator"
    for t in ("iverilog", "vvp"):
        if shutil.which(t) is None:
            raise SetupError("%r not found in PATH (and verilator not found)" % t)
    return "iverilog"


def simulate(files, work):
    work.mkdir(parents=True, exist_ok=True)
    sim_tool = need_tools()
    if sim_tool == "verilator":
        mdir = work / "obj_dir"
        cmd = [
            "verilator", "--binary", "--timing", "--no-sched-zero-delay",
            "-Wno-WIDTHTRUNC", "-Wno-WIDTHEXPAND", "-Wno-BLKSEQ", "-Wno-TIMESCALEMOD",
            "-j", "2", "--top-module", "tb_nexa_rc", "--Mdir", str(mdir),
        ] + [str(f) for f in files] + [str(TB)]
        c = subprocess.run(cmd, capture_output=True, text=True)
        if c.returncode != 0:
            return "COMPILE", c.stdout + c.stderr
        exe = mdir / "Vtb_nexa_rc"
        try:
            r = subprocess.run([str(exe)], capture_output=True, text=True, timeout=SIM_TIMEOUT)
        except subprocess.TimeoutExpired:
            return "TIMEOUT", ""
        return "OK", r.stdout + r.stderr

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
            if "FAIL" in line or "TB RESULT" in line:
                print(line)
    print("\nRESULT: %s" % v)
    return 0 if v == "PASS" else 1


def run_mutation(mut):
    mid, desc, fname, old, new = mut
    work = Path(tempfile.mkdtemp(prefix="nexa_rc_mut_%s_" % mid))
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
    ap = argparse.ArgumentParser(description="NEXA RC regression / mutation check")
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
