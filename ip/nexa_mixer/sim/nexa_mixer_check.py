#!/usr/bin/env python3
"""
NEXA-SoC | nexa_mixer_check.py
------------------------------------------------------------------------------
Regression + mutation check for Motor Mixer IP (Icarus Verilog).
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
TB          = ROOT / "ip/nexa_mixer/tb/tb_nexa_mixer.v"
BUILD       = HERE / "build"
SIM_TIMEOUT = 120

FILES = [
    ROOT / "ip/nexa_bus/nexa_apb/rtl/nexa_apb_regif.v",
    ROOT / "ip/nexa_mixer/rtl/nexa_mixer.v",
]

MUTATIONS = [
    ("M01", "arm_i failsafe pin ignored on armed_run_q", "nexa_mixer.v",
     "armed_run_q <= arm_q & arm_i;",
     "armed_run_q <= arm_q;"),
    ("M02", "Airmode desaturation offset bypassed", "nexa_mixer.v",
     "off_q <= air_q ? off_b : 22'sd0;",
     "off_q <= 22'sd0;"),
    ("M03", "Lower airmode boost off_b ignored", "nexa_mixer.v",
     "wire signed [21:0] off_b  = ((rmin_q + off_a) < minc_s) ? (minc_s - rmin_q) : off_a;",
     "wire signed [21:0] off_b  = off_a;"),
    ("M04", "Zero-row unused motor still drives MINC when armed", "nexa_mixer.v",
     "out_q[m_q] <= (armed_run_q && act_v[m_q]) ? {4'd0, vcl[11:0]} : 16'd0;",
     "out_q[m_q] <= armed_run_q ? {4'd0, vcl[11:0]} : 16'd0;"),
    ("M05", "Throttle clamp > 2047 missing", "nexa_mixer.v",
     "wire [11:0] thr_lim = thrext_q ? ((thr_ext_i > 16'd2047) ? 12'd2047 : thr_ext_i[11:0])",
     "wire [11:0] thr_lim = thrext_q ? thr_ext_i[11:0]"),
    ("M06", "Matrix/limits unlocked while BUSY", "nexa_mixer.v",
     "end else if (st_q == S_IDLE) begin",
     "end else begin"),
    ("M07", "Overrun while BUSY not counted", "nexa_mixer.v",
     "if (in_valid_i && (st_q != S_IDLE)) begin",
     "if (1'b0) begin"),
    ("M08", "Expanded motor > 4 skipped by hardcoded 2-bit last_mot", "nexa_mixer.v",
     "wire           last_mot   = ({1'b0, m_q} == mot_last_v);",
     "wire           last_mot   = (m_q[1:0] == 2'd3);"),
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
    work = Path(tempfile.mkdtemp(prefix="nexa_mixer_mut_%s_" % mid))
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
    ap = argparse.ArgumentParser(description="NEXA Mixer regression / mutation check")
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
