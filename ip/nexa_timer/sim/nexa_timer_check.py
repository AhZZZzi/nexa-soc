#!/usr/bin/env python3
"""
NEXA-SoC | nexa_timer_check.py
------------------------------------------------------------------------------
Regression + mutation check for the multi-channel APB Timer IP (Icarus Verilog).

  python3 nexa_timer_check.py run              compile + simulate, print summary
  python3 nexa_timer_check.py mutate           inject bugs one by one, expect FAIL
  python3 nexa_timer_check.py mutate --list    list the mutations
  python3 nexa_timer_check.py mutate --only M03 M07

Exit code 0 = everything as expected, 1 = a test failed / a bug was missed,
2 = setup problem (tool or file missing).

Location : ip/nexa_timer/sim/nexa_timer_check.py  (the repo root is 3 levels up)
Needs    : python3, iverilog + vvp
------------------------------------------------------------------------------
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
FILELIST    = ROOT / "ip/nexa_timer/nexa_timer.f"
TB          = ROOT / "ip/nexa_timer/tb/tb_nexa_timer.v"
BUILD       = HERE / "build"
SIM_TIMEOUT = 600

# (id, description, file, original text, replacement text)
MUTATIONS = [
    ("M01", "raising COMPARE fails to re-arm one-shot", "nexa_timer_ch.v",
     "if (!match)\n                stopped_q <= 1'b0;",
     "if (1'b0)\n                stopped_q <= 1'b0;"),
    ("M02", "one-shot fires tc_o repeatedly when stopped", "nexa_timer_ch.v",
     "else if (!load_i && en_i && tick && match && (mode_i || !stopped_q))",
     "else if (!load_i && en_i && tick && match)"),
    ("M03", "prescaler off by one (divides by N instead of N+1)", "nexa_timer_ch.v",
     "wire            tick = en_i & (psc_q == prescaler_i);",
     "wire            tick = en_i & (psc_q == (prescaler_i - PSC_ONE));"),
    ("M04", "continuous mode fails to reload", "nexa_timer_ch.v",
     "cnt_q <= match ? reload_i : (cnt_q + CNT_ONE);",
     "cnt_q <= cnt_q + CNT_ONE;"),
    ("M05", "counter load_i does not re-arm one-shot", "nexa_timer_ch.v",
     "if (load_i) begin\n            cnt_q     <= load_val_i;\n            stopped_q <= 1'b0;",
     "if (load_i) begin\n            cnt_q     <= load_val_i;\n            stopped_q <= stopped_q;"),
    ("M06", "coincident tc_w lost during STATUS W1C", "nexa_apb_timer.v",
     "status_q[g] <= (status_q[g] & ~st_clr) | tc_w[g];",
     "status_q[g] <= (status_q[g] | tc_w[g]) & ~st_clr;"),
    ("M07", "COMPARE ignores byte strobes", "nexa_apb_timer.v",
     "wire [WIDTH-1:0] cmp_n  = (cmp_q[g*WIDTH +: WIDTH] & ~strb_mask[WIDTH-1:0]) | wd_m[WIDTH-1:0];",
     "wire [WIDTH-1:0] cmp_n  = reg_wdata[WIDTH-1:0];"),
    ("M08", "IRQ_EN mask ignored on irq_pending_w", "nexa_apb_timer.v",
     "assign irq_pending_w[g] = status_q[g] & ctrl_q[g*3 + 2];",
     "assign irq_pending_w[g] = status_q[g];"),
    ("M09", "channel 15 blocked by 3-bit NUM_CH comparison", "nexa_apb_timer.v",
     "({1'b0, ch_sel} < NUM_CH_5);",
     "(ch_sel[2:0] < NUM_CH[2:0]);"),
    ("M10", "CAP magic ID wrong", "nexa_apb_timer.v",
     "16'h544D",
     "16'h544E"),
    ("M11", "unmapped address gives no PSLVERR", "nexa_apb_timer.v",
     "else if (!is_global) begin\n            ch_err = 1'b1;",
     "else if (!is_global) begin\n            ch_err = 1'b0;"),
    ("M12", "RO IRQ_AGG write gives no PSLVERR", "nexa_apb_timer.v",
     "if (is_irq_agg) begin\n            reg_rdata = irq_agg_ext;\n            reg_err   = reg_pwrite;",
     "if (is_irq_agg) begin\n            reg_rdata = irq_agg_ext;\n            reg_err   = 1'b0;"),
]


class SetupError(Exception):
    pass


def need_tools():
    missing = [t for t in ("iverilog", "vvp") if shutil.which(t) is None]
    if missing:
        raise SetupError("missing tool(s): %s" % ", ".join(missing))


def parse_filelist(fl, files=None, inc=None):
    files = [] if files is None else files
    inc = [] if inc is None else inc
    if not fl.is_file():
        raise SetupError("filelist not found: %s" % fl)
    for raw in fl.read_text().splitlines():
        line = raw.split("//")[0].strip()
        if not line:
            continue
        if line.startswith("+incdir+"):
            inc.append(ROOT / line[len("+incdir+"):])
        elif line.startswith("-f"):
            parse_filelist(ROOT / line[2:].strip(), files, inc)
        else:
            files.append(ROOT / line)
    return files, inc


def check_files(files):
    missing = [str(f.relative_to(ROOT)) for f in files + [TB] if not f.is_file()]
    if missing:
        raise SetupError("file(s) listed but not found:\n  " + "\n  ".join(missing))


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
        r = subprocess.run(["vvp", "-n", str(vvp)], capture_output=True, text=True,
                           timeout=SIM_TIMEOUT)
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
    files, inc = parse_filelist(FILELIST)
    check_files(files)
    status, out = simulate(files, inc, BUILD)
    v = verdict(status, out)
    if args.verbose or v in ("COMPILE", "TIMEOUT"):
        print(out)
    else:
        for line in out.splitlines():
            if line.startswith("[TEST") or "FAIL" in line or "TB RESULT" in line:
                print(line)
    print("\nRESULT: %s" % v)
    return 0 if v == "PASS" else 1


def run_mutation(mut, files, inc):
    mid, desc, fname, old, new = mut
    work = Path(tempfile.mkdtemp(prefix="nexa_timer_mut_%s_" % mid))
    try:
        copies, patched = [], False
        for f in files:
            dst = work / f.name
            text = f.read_text()
            if f.name == fname:
                if old not in text:
                    return mid, desc, "ERROR", "pattern not found in %s" % fname
                text, patched = text.replace(old, new, 1), True
            dst.write_text(text)
            copies.append(dst)
        if not patched:
            return mid, desc, "ERROR", "%s not in filelist" % fname
        status, out = simulate(copies, [work] + inc, work / "b")
        v = verdict(status, out)
        fails = len(re.findall(r"FAIL", out))
        tests = sorted(set(int(t) for t in re.findall(r"\(test (\d+),", out)))
        if v == "PASS":
            return mid, desc, "MISSED", "testbench still passes"
        if v == "COMPILE":
            return mid, desc, "ERROR", "mutant does not compile"
        info = "%d failing checks" % fails
        if tests:
            info += ", tests " + ",".join(map(str, tests))
        return mid, desc, "CAUGHT", info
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
        unknown = wanted - {m[0] for m in MUTATIONS}
        if unknown:
            raise SetupError("unknown mutation id(s): %s" % ", ".join(sorted(unknown)))
    need_tools()
    files, inc = parse_filelist(FILELIST)
    check_files(files)

    print("baseline (unmodified RTL) ... ", end="", flush=True)
    status, out = simulate(files, inc, BUILD)
    v = verdict(status, out)
    print(v)
    if v != "PASS":
        return 1

    jobs = args.jobs or os.cpu_count() or 1
    with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as ex:
        results = list(ex.map(lambda m: run_mutation(m, files, inc), muts))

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
    ap = argparse.ArgumentParser(description="NEXA Timer regression / mutation check")
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run", help="compile and simulate the testbench")
    r.add_argument("-v", "--verbose", action="store_true")
    r.set_defaults(fn=cmd_run)
    m = sub.add_parser("mutate", help="inject bugs and check the testbench catches them")
    m.add_argument("--list", action="store_true")
    m.add_argument("--only", nargs="+", metavar="ID")
    m.add_argument("-j", "--jobs", type=int)
    m.set_defaults(fn=cmd_mutate)
    args = ap.parse_args()
    try:
        return args.fn(args)
    except SetupError as e:
        print("setup error: %s" % e, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
