#!/usr/bin/env python3
"""
NEXA-SoC | nexa_gpio_check.py
------------------------------------------------------------------------------
Regression + mutation check for the GPIO / boot-mode IP (Icarus Verilog).

  python3 nexa_gpio_check.py run              compile + simulate, print summary
  python3 nexa_gpio_check.py mutate           inject bugs one by one, expect FAIL
  python3 nexa_gpio_check.py mutate --list    list the mutations
  python3 nexa_gpio_check.py mutate --only M03 M07

Exit code 0 = everything as expected, 1 = a test failed / a bug was missed,
2 = setup problem (tool or file missing).

Location : ip/nexa_gpio/sim/nexa_gpio_check.py  (the repo root is 3 levels up)
Needs    : python3, iverilog + vvp   (sudo apt install iverilog)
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

HERE     = Path(__file__).resolve().parent            # ip/nexa_gpio/sim
ROOT     = HERE.parents[2]                            # nexa/
FILELIST = ROOT / "ip/nexa_gpio/nexa_gpio.f"
TB       = ROOT / "ip/nexa_gpio/tb/tb_nexa_gpio.v"
BUILD    = HERE / "build"
SIM_TIMEOUT = 600                                      # seconds per simulation

# (id, description, file, original text, replacement text)
MUTATIONS = [
 ("M01", "edge detect not armed after reset", "nexa_gpio_bank.v",
  "{NUM_GPIO{armed}} &", "{NUM_GPIO{1'b1}} &"),
 ("M02", "edge detect armed one cycle too early", "nexa_gpio_bank.v",
  "wire                armed = arm_q[SYNC_STAGES];",
  "wire                armed = arm_q[SYNC_STAGES-1];"),
 ("M03", "edge lost when it arrives with a W1C", "nexa_gpio_bank.v",
  "((sticky_q & ~int_clr_i) | edge_ev) & int_type_i",
  "((sticky_q | edge_ev) & ~int_clr_i) & int_type_i"),
 ("M04", "rising/falling polarity swapped", "nexa_gpio_bank.v",
  "(int_pol_i & rise) | (~int_pol_i & fall)",
  "(int_pol_i & fall) | (~int_pol_i & rise)"),
 ("M05", "level polarity inverted", "nexa_gpio_bank.v",
  "(int_pol_i & din_w) | (~int_pol_i & ~din_w)",
  "(int_pol_i & ~din_w) | (~int_pol_i & din_w)"),
 ("M06", "irq not masked by INT_EN", "nexa_gpio_bank.v",
  "irq_q <= |(int_stat_o & int_en_i);", "irq_q <= |int_stat_o;"),
 ("M07", "sticky bit survives a switch to level type", "nexa_gpio_bank.v",
  "| edge_ev) & int_type_i;", "| edge_ev);"),
 ("M08", "boot: no stable-cycle clamp", "nexa_boot_mode.v",
  "localparam STABLE_EFF = (STABLE_CYCLES < SYNC_STAGES + 2) ? (SYNC_STAGES + 2)\n"
  "                                                              : STABLE_CYCLES;",
  "localparam STABLE_EFF = STABLE_CYCLES;"),
 ("M09", "boot: value re-latched after lock", "nexa_boot_mode.v",
  "if (!lock_q) begin", "if (1'b1) begin"),
 ("M10", "boot: timeout flag never set", "nexa_boot_mode.v",
  "tmo_q  <= 1'b1;", "tmo_q  <= 1'b0;"),
 ("M11", "DATA_OUT ignores byte strobes", "nexa_apb_gpio.v",
  "wire [31:0] out_n   = (out_x   & ~strb_mask) | wd_m;",
  "wire [31:0] out_n   = (out_x   & ~strb_mask) | reg_wdata;"),
 ("M12", "DATA_TOG behaves like SET", "nexa_apb_gpio.v",
  "out_q ^  wd_m[NUM_GPIO-1:0]", "out_q |  wd_m[NUM_GPIO-1:0]"),
 ("M13", "write to INT_MASKED gives no error", "nexa_apb_gpio.v",
  "A_INT_MASKED: begin reg_rdata = masked_x;  reg_err = reg_pwrite; end",
  "A_INT_MASKED: begin reg_rdata = masked_x;  reg_err = 1'b0; end"),
 ("M14", "CAP register wrong", "nexa_apb_gpio.v", "16'h4750", "16'h4751"),
 ("M15", "unmapped address gives no error", "nexa_apb_gpio.v",
  "default:      begin reg_rdata = 32'd0;     reg_err = 1'b1;       end",
  "default:      begin reg_rdata = 32'd0;     reg_err = 1'b0;       end"),
 ("M16", "W1C ignores the write data", "nexa_apb_gpio.v",
  "wr_int_stat ? wd_m[NUM_GPIO-1:0]", "wr_int_stat ? {NUM_GPIO{1'b1}}"),
 ("M17", "DIR reset value ignored", "nexa_apb_gpio.v",
  "dir_q   <= DIR_RESET;", "dir_q   <= {NUM_GPIO{1'b0}};"),
 ("M18", "bank synchroniser depth hard-coded", "nexa_apb_gpio.v",
  ".SYNC_STAGES(SYNC_STAGES)) u_bank", ".SYNC_STAGES(2)) u_bank"),
]


class SetupError(Exception):
    pass


# ----------------------------------------------------------------------------
# helpers
# ----------------------------------------------------------------------------
def need_tools():
    missing = [t for t in ("iverilog", "vvp") if shutil.which(t) is None]
    if missing:
        raise SetupError("missing tool(s): %s  ->  sudo apt install iverilog"
                         % ", ".join(missing))


def parse_filelist(fl, files=None, inc=None):
    """Read a Questa-style .f file (paths relative to the repo root)."""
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
        raise SetupError("file(s) listed but not found (run from the right tree?):\n  "
                         + "\n  ".join(missing))


def simulate(files, inc, work):
    """Compile + run. Returns (status, output); status in OK / COMPILE / TIMEOUT."""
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
    """PASS / FAIL / COMPILE / TIMEOUT from a simulate() result."""
    if status != "OK":
        return status
    m = re.search(r"TB RESULT: (\S+)", out)
    return "PASS" if (m and m.group(1) == "PASS") else "FAIL"


# ----------------------------------------------------------------------------
# run
# ----------------------------------------------------------------------------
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
            if line.startswith("[TEST") or "FAIL" in line or "Checks run" in line \
               or "TB RESULT" in line:
                print(line)
    print("\nRESULT: %s" % v)
    return 0 if v == "PASS" else 1


# ----------------------------------------------------------------------------
# mutate
# ----------------------------------------------------------------------------
def run_mutation(mut, files, inc):
    mid, desc, fname, old, new = mut
    work = Path(tempfile.mkdtemp(prefix="nexa_mut_%s_" % mid))
    try:
        copies, patched = [], False
        for f in files:
            dst = work / f.name
            text = f.read_text()
            if f.name == fname:
                if old not in text:
                    return mid, desc, "ERROR", "pattern not found in %s (RTL changed?)" % fname
                text, patched = text.replace(old, new, 1), True
            dst.write_text(text)
            copies.append(dst)
        if not patched:
            return mid, desc, "ERROR", "%s is not in the filelist" % fname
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
            print("%s  %-45s (%s)" % (m[0], m[1], m[2]))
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
        print("The unmodified design must PASS first. Run:  nexa_gpio_check.py run")
        return 1

    jobs = args.jobs or os.cpu_count() or 1
    with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as ex:
        results = list(ex.map(lambda m: run_mutation(m, files, inc), muts))

    bad = 0
    print()
    for mid, desc, res, info in results:
        print("%s  %-45s %-7s %s" % (mid, desc, res, info))
        bad += res != "CAUGHT"
    caught = len(results) - bad
    print("\n%d/%d injected bugs caught" % (caught, len(results)))
    return 0 if bad == 0 else 1


# ----------------------------------------------------------------------------
def main():
    if hasattr(signal, "SIGPIPE"):                      # allow  ... | head
        signal.signal(signal.SIGPIPE, signal.SIG_DFL)
    ap = argparse.ArgumentParser(description="NEXA GPIO regression / mutation check")
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run", help="compile and simulate the testbench")
    r.add_argument("-v", "--verbose", action="store_true", help="print the full simulator output")
    r.set_defaults(fn=cmd_run)
    m = sub.add_parser("mutate", help="inject bugs and check the testbench catches them")
    m.add_argument("--list", action="store_true", help="list the mutations and exit")
    m.add_argument("--only", nargs="+", metavar="ID", help="run only these mutation ids")
    m.add_argument("-j", "--jobs", type=int, help="parallel simulations (default: CPU count)")
    m.set_defaults(fn=cmd_mutate)
    args = ap.parse_args()
    try:
        return args.fn(args)
    except SetupError as e:
        print("setup error: %s" % e, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())