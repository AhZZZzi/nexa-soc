#!/usr/bin/env python3
"""
NEXA-SoC | nexa_pid_check.py
------------------------------------------------------------------------------
Regression + mutation check for Hardware Rate PID IP (Icarus Verilog).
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
TB          = ROOT / "ip/nexa_pid/tb/tb_nexa_pid.v"
BUILD       = HERE / "build"
SIM_TIMEOUT = 120

FILES = [
    ROOT / "ip/nexa_bus/nexa_apb/rtl/nexa_apb_regif.v",
    ROOT / "ip/nexa_pid/rtl/nexa_pid.v",
]

MUTATIONS = [
    ("M01", "Error sign inverted (meas - sp instead of sp - meas)", "nexa_pid.v",
     "err_q <= {spv_q[ax_q][15], spv_q[ax_q]} - {meas_q[ax_q][15], meas_q[ax_q]};",
     "err_q <= {meas_q[ax_q][15], meas_q[ax_q]} - {spv_q[ax_q][15], spv_q[ax_q]};"),
    ("M02", "Anti-windup push check disabled", "nexa_pid.v",
     "wire               push       = sat && (err_q != 17'sd0) && ((oraw_q > 0) == (err_q > 0));",
     "wire               push       = 1'b0;"),
    ("M03", "IHOLD pin ignored on integrator freeze", "nexa_pid.v",
     "wire               ihold_eff  = ihold_q | ihold_i;",
     "wire               ihold_eff  = ihold_q;"),
    ("M04", "ICLR ignored on sample start", "nexa_pid.v",
     "if (init_q[ax_q] || iclr_run_q) begin",
     "if (init_q[ax_q]) begin"),
    ("M05", "Disabled EN=0 leaves outputs untouched instead of 0", "nexa_pid.v",
     "if (!en_q) begin",
     "if (1'b0) begin"),
    ("M06", "Gains unlocked while BUSY", "nexa_pid.v",
     "end else if ((st_q == S_IDLE) && ax_ok) begin",
     "end else if (ax_ok) begin"),
    ("M07", "Overrun while BUSY not counted", "nexa_pid.v",
     "if (in_valid_i && (st_q != S_IDLE)) begin",
     "if (1'b0) begin"),
    ("M08", "Expanded axis 4 blocked by hardcoded 2-bit index", "nexa_pid.v",
     "wire               last_ax    = ({1'b0, ax_q} == ax_last_v);",
     "wire               last_ax    = (ax_q[1:0] == 2'd2);"),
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
    work = Path(tempfile.mkdtemp(prefix="nexa_pid_mut_%s_" % mid))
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
    ap = argparse.ArgumentParser(description="NEXA PID regression / mutation check")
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
