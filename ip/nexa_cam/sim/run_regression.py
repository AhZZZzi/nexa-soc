#!/usr/bin/env python3
# ------------------------------------------------------------------------------
#  NEXA-SoC | UAV AI System-on-Chip
# ------------------------------------------------------------------------------
#  File        : run_regression.py
#  Description : One command that gives evidence the camera interface works.
#                  1. SCENARIOS  - runs tb_nexa_cam_full in many configurations
#                                  (pixel format, VSYNC/HREF polarity, clock
#                                  ratios, FIFO depth, X handling).
#                  2. MODEL      - re-checks every frame with an independent
#                                  Python model of the packing rules (reads the
#                                  cam_sent.txt / cam_rx.txt files the testbench
#                                  writes with DUMP=1). The Verilog testbench and
#                                  this model were written separately, so they
#                                  must agree.
#                  3. MUTATIONS  - injects known bugs into a copy of the RTL and
#                                  checks that the testbench (or the model)
#                                  reports FAIL. A testbench that cannot catch
#                                  an injected bug proves nothing.
#                Writes regress_report/report.md and regress_report/results.csv.
#  Usage       : python run_regression.py [--sim auto|questa|iverilog]
#                                         [--quick] [--no-mutation]
#                                         [--only-mutation] [--filter TEXT]
#                Run it from anywhere; paths are relative to this file
#                (ip/nexa_cam/sim). Exit code 0 only if every scenario passes
#                and every injected bug is caught.
#  Version     : 1.0
# ------------------------------------------------------------------------------
import argparse
import csv
import glob
import hashlib
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
CAM = HERE.parent
IP = CAM.parent
RTL = CAM / "rtl"
TB = CAM / "tb" / "tb_nexa_cam_full.v"
WORK = HERE / "regress_work"
REPORT = HERE / "regress_report"
TOP = "tb_nexa_cam_full"
TIMEOUT_S = 900


# ------------------------------------------------------------------------------
# source files
# ------------------------------------------------------------------------------
def find_src(name, dirs):
    for d in dirs:
        p = Path(d) / name
        if p.exists():
            return p
    sys.exit("ERROR: %s not found in: %s" % (name, ", ".join(str(d) for d in dirs)))


def rtl_sources(override=None):
    """Compile order. `override` maps a file name to a replacement path."""
    override = override or {}
    srcs = [
        find_src("nexa_cdc_sync.v", [IP / "nexa_common" / "rtl", RTL]),
        find_src("nexa_async_fifo.v", [IP / "nexa_common" / "rtl", RTL]),
        find_src("nexa_axi_regif.v",
                 [IP / "nexa_bus" / "nexa_axi" / "rtl", IP / "nexa_bus" / "axi" / "rtl", RTL]),
        RTL / "nexa_dvp_rx.v",
        RTL / "nexa_cam_if.v",
    ]
    return [Path(override.get(p.name, p)) for p in srcs]


# ------------------------------------------------------------------------------
# simulators
# ------------------------------------------------------------------------------
VERBOSE = False


def sh(cmd, cwd, timeout=TIMEOUT_S):
    if VERBOSE:
        print("    $ (cd %s) %s" % (cwd, " ".join(str(c) for c in cmd)))
    r = subprocess.run([str(c) for c in cmd], cwd=str(cwd), stdout=subprocess.PIPE,
                       stderr=subprocess.STDOUT, text=True, encoding="utf-8",
                       errors="replace", timeout=timeout)
    return r.returncode, r.stdout


def is_wsl():
    try:
        return os.name == "posix" and "microsoft" in Path("/proc/version").read_text().lower()
    except OSError:
        return False


def to_linux_path(p):
    """C:\\x\\y or C:/x/y  ->  /mnt/c/x/y when running inside WSL."""
    p = str(p)
    if is_wsl() and re.match(r"^[A-Za-z]:[\\/]", p):
        rc, out = sh(["wslpath", "-u", p], HERE)
        if rc == 0 and out.strip():
            return out.strip()
    return p


def explain(out):
    """Turn a simulator failure log into a hint."""
    low = out.lower()
    hints = []
    if "license" in low or "lm_license" in low or "mgls" in low or "checkout" in low:
        hints.append("License problem. Open Questa once from the Windows Start menu and check it starts; "
                     "if it does, run this script from PowerShell (python run_regression.py ...) instead of WSL.")
    if "not found" in low or "cannot find" in low or "no such file" in low:
        hints.append("A file or command was not found: check QUESTA_BIN and that the project is under /mnt/c.")
    if "error loading design" in low or "(vsim-3" in low and "error" in low:
        hints.append("The design did not load: read the first '** Error' line above.")
    if "unable to" in low and "work" in low:
        hints.append("The 'work' library could not be used: delete regress_work/ and retry.")
    if not hints:
        hints.append("Read the lines above; send them (or regress_report/fail_*.log) for diagnosis.")
    return hints


def tail(out, n=25):
    lines = [l for l in out.splitlines() if l.strip()]
    return "\n".join("      | " + l for l in lines[-n:])


class Questa:
    name = "questa"

    def __init__(self, bindir):
        bindir = Path(to_linux_path(bindir))
        self.win_exe = (bindir / "vsim.exe").exists()          # Windows build
        ext = ".exe" if self.win_exe else ""
        self.bindir = bindir
        self.vlib = str(bindir / ("vlib" + ext))
        self.vlog = str(bindir / ("vlog" + ext))
        self.vsim = str(bindir / ("vsim" + ext))
        self.from_wsl = is_wsl() and self.win_exe              # Windows exe started from WSL
        if self.from_wsl and not str(HERE).startswith("/mnt/"):
            sys.exit("ERROR: running a Windows Questa from WSL needs the project on a Windows drive "
                     "(/mnt/c/...). This folder is %s" % HERE)

    def wpath(self, p):
        """Path handed to a Windows executable (C:/... style when started from WSL)."""
        p = Path(p)
        if not self.from_wsl:
            return p.as_posix()
        rc, out = sh(["wslpath", "-m", str(p)], HERE)
        if rc != 0 or not out.strip():
            sys.exit("ERROR: wslpath could not convert %s" % p)
        return out.strip()

    def prepare(self, workdir, sources):
        workdir.mkdir(parents=True, exist_ok=True)
        if (workdir / "work").exists():
            shutil.rmtree(workdir / "work")
        sh([self.vlib, "work"], workdir)
        rc, out = sh([self.vlog, "-work", "work"] + [self.wpath(s) for s in sources] + [self.wpath(TB)], workdir)
        if rc != 0 or re.search(r"Errors:\s*[1-9]", out):
            return False, out
        return True, out

    def smoke(self, workdir):
        """Load the design (no run): proves license, library and elaboration work."""
        cmd = [self.vsim, "-c", "-voptargs=+acc", "-onfinish", "exit", "work." + TOP,
               "-do", "echo NEXA_SMOKE_OK; quit -f"]
        rc, out = sh(cmd, workdir)
        return ("NEXA_SMOKE_OK" in out), out

    def run(self, workdir, params):
        cmd = [self.vsim, "-c", "-voptargs=+acc", "-onfinish", "exit"]
        cmd += ["-g%s=%s" % (k, v) for k, v in params.items()]
        cmd += ["work." + TOP, "-do", "run -all; quit -f"]
        return sh(cmd, workdir)


class Iverilog:
    name = "iverilog"

    def __init__(self, bindir=None):
        self.iv = shutil.which("iverilog") or "iverilog"
        self.vvp = shutil.which("vvp") or "vvp"
        self.sources = []

    def prepare(self, workdir, sources):
        workdir.mkdir(parents=True, exist_ok=True)
        self.sources = sources
        return True, ""

    def smoke(self, workdir):
        return True, ""

    def run(self, workdir, params):
        cmd = [self.iv, "-g2012", "-o", "sim.vvp"]
        for k, v in params.items():
            cmd += ["-P", "%s.%s=%s" % (TOP, k, v)]
        cmd += [s.as_posix() for s in self.sources] + [TB.as_posix()]
        rc, out = sh(cmd, workdir)
        if rc != 0:
            return rc, out
        return sh([self.vvp, "sim.vvp"], workdir)


def find_questa():
    names = ("vsim.exe", "vsim")
    q = os.environ.get("QUESTA_BIN")
    if q:
        q = to_linux_path(q)
        if any((Path(q) / n).exists() for n in names):
            return q
        print("WARNING: QUESTA_BIN=%s does not contain vsim" % q)
    w = shutil.which("vsim") or shutil.which("vsim.exe")
    if w:
        return str(Path(w).parent)
    roots = ["C:", "/mnt/c"] if os.name == "nt" or is_wsl() else []
    pats = []
    for r in roots:
        pats += [r + "/altera_lite/*/questa_fse/win64", r + "/altera_lite/*/questa_fe/win64",
                 r + "/intelFPGA*/*/questa_*/win64", r + "/intelFPGA_pro/*/questa_*/win64",
                 r + "/questasim*/win64", r + "/questasim64*/win64"]
    pats += ["/opt/intelFPGA*/*/questa_*/linux_x86_64", "/opt/questasim/linux_x86_64"]
    for p in pats:
        for d in sorted(glob.glob(p), reverse=True):
            if any((Path(d) / n).exists() for n in names):
                return d
    return None


def pick_sim(choice):
    if choice in ("auto", "questa"):
        q = find_questa()
        if q:
            print("Questa    : %s" % q)
            return Questa(q)
        if choice == "questa":
            sys.exit("ERROR: Questa not found. Set QUESTA_BIN to the folder that contains vsim(.exe), e.g.\n"
                     "  export QUESTA_BIN=/mnt/c/altera_lite/25.1std/questa_fse/win64      (WSL)\n"
                     "  set QUESTA_BIN=C:\\altera_lite\\25.1std\\questa_fse\\win64            (Windows)\n"
                     "or put vsim in PATH.")
    if shutil.which("iverilog") and shutil.which("vvp"):
        return Iverilog()
    sys.exit("ERROR: no simulator found (need Questa or iverilog).")


# ------------------------------------------------------------------------------
# independent reference model (written from the packing rules, not copied
# from the testbench)
# ------------------------------------------------------------------------------
def parse_sent(path):
    frames = []
    cur = None
    for line in Path(path).read_text().splitlines():
        line = line.strip()
        if not line:
            continue
        if line.startswith("F "):
            _, fid, w, h, cap = line.split()
            cur = {"id": int(fid), "w": int(w), "h": int(h), "cap": int(cap), "lines": []}
            frames.append(cur)
        else:
            cur["lines"].append(bytes.fromhex(line))
    return frames


def parse_rx(path):
    """('W', data, last) for every word, ('R',) where the testbench applied a reset."""
    items = []
    for line in Path(path).read_text().splitlines():
        line = line.strip()
        if not line:
            continue
        if line == "RESET":
            items.append(("R",))
        else:
            d, l = line.split()
            items.append(("W", int(d, 16), int(l)))
    return items


def model_words(frame, fmt):
    """FMT 0: every byte is a pixel.  FMT 1: YUYV, keep the even bytes (Y) of each
    line.  FMT 2: 16-bit pixel = (first byte << 8) | second byte.  Pixels are
    packed into 32-bit words, first pixel in the lowest lane, the last partial
    word is zero padded."""
    pixels = []
    for ln in frame["lines"]:
        if fmt == 0:
            pixels += list(ln)
        elif fmt == 1:
            pixels += list(ln[0::2])
        else:
            pixels += [(ln[i] << 8) | ln[i + 1] for i in range(0, len(ln), 2)]
    if len(pixels) != frame["w"] * frame["h"]:
        return None, "frame %d: %d pixels sent, expected %d" % (frame["id"], len(pixels), frame["w"] * frame["h"])
    pw = 16 if fmt == 2 else 8
    ppw = 32 // pw
    words = []
    for i in range(0, len(pixels), ppw):
        v = 0
        for j, p in enumerate(pixels[i:i + ppw]):
            v |= p << (pw * j)
        words.append(v)
    return words, None


def model_check(workdir, fmt):
    sent = Path(workdir) / "cam_sent.txt"
    rx = Path(workdir) / "cam_rx.txt"
    if not sent.exists() or not rx.exists():
        return 0, 0, ["dump files missing (testbench did not finish?)"]
    frames = parse_sent(sent)
    words = parse_rx(rx)
    groups, cur, aborted = [], [], 0
    for it in words:
        if it[0] == "R":                    # reset: a half-captured frame is dropped
            if cur:
                aborted += 1
            cur = []
            continue
        cur.append(it[1])
        if it[2]:
            groups.append(cur)
            cur = []
    problems = []
    if cur:
        problems.append("%d receiver words after the last frame end (no LAST flag)" % len(cur))
    expected = [f for f in frames if f["cap"]]
    if len(groups) != len(expected):
        problems.append("receiver produced %d frames, %d were supposed to be captured" % (len(groups), len(expected)))
    nwords = 0
    for g, f in zip(groups, expected):
        exp, err = model_words(f, fmt)
        if err:
            problems.append(err)
            continue
        nwords += len(g)
        if len(g) != len(exp):
            problems.append("frame %d: %d words, model says %d" % (f["id"], len(g), len(exp)))
            continue
        for k, (a, b) in enumerate(zip(g, exp)):
            if a != b:
                problems.append("frame %d word %d: DUT %08x, model %08x" % (f["id"], k, a, b))
                break
    return min(len(groups), len(expected)), nwords, problems[:6]


# ------------------------------------------------------------------------------
# one simulation + verdict
# ------------------------------------------------------------------------------
def run_case(sim, workdir, params):
    for f in ("cam_sent.txt", "cam_rx.txt"):
        p = Path(workdir) / f
        if p.exists():
            p.unlink()
    p = dict(params)
    p["DUMP"] = 1
    t0 = time.time()
    try:
        rc, out = sim.run(workdir, p)
    except subprocess.TimeoutExpired:
        return {"tb": "TIMEOUT", "errors": -1, "model": "n/a", "frames": 0, "words": 0,
                "problems": ["simulation timed out"], "secs": time.time() - t0, "log": ""}
    m = re.search(r"TB RESULT:\s*(PASS|FAIL[^\r\n]*)", out)
    tb = "PASS" if (m and m.group(1) == "PASS") else ("FAIL" if m else "NO-RESULT")
    errs = len([l for l in out.splitlines() if "FAIL" in l and "TB RESULT" not in l])
    fmt = int(p.get("FMT", 0))
    frames, nwords, problems = model_check(workdir, fmt)
    return {"tb": tb, "errors": errs, "model": "OK" if not problems else "MISMATCH",
            "frames": frames, "words": nwords, "problems": problems,
            "secs": time.time() - t0, "log": out,
            "detail": (m.group(1) if m else "no TB RESULT line (rc=%s)" % rc)}


# ------------------------------------------------------------------------------
# RTL code coverage (Verilator): which RTL lines / bits did the scenarios reach?
# Verilator is used for this step whichever simulator ran the regression,
# because it writes plain coverage files that can be merged across scenarios.
# ------------------------------------------------------------------------------
COV_SCENARIOS = ["fmt0_vsync_blank1_href_active1", "fmt1_vsync_blank1_href_active1",
                 "fmt2_vsync_blank1_href_active1", "fmt0_vsync_blank0_href_active0",
                 "fmt2_fifo_addr_w4"]

SIM_MAIN = """#include "V%(top)s.h"
#include "verilated.h"
#include "verilated_cov.h"
#include <memory>
int main(int argc, char** argv) {
    const std::unique_ptr<VerilatedContext> ctx{new VerilatedContext};
    ctx->commandArgs(argc, argv);
    const std::unique_ptr<V%(top)s> top{new V%(top)s{ctx.get()}};
    while (!ctx->gotFinish()) {
        top->eval();
        if (!top->eventsPending()) break;
        ctx->time(top->nextTimeSlot());
    }
    top->final();
    ctx->coveragep()->write("coverage.dat");
    return 0;
}
""" % {"top": TOP}


def verilator_version():
    vl = shutil.which("verilator")
    if not vl or not shutil.which("verilator_coverage"):
        return None
    try:
        rc, out = sh([vl, "--version"], HERE, 30)
        m = re.search(r"Verilator\s+(\d+)\.(\d+)", out)
        return (int(m.group(1)), int(m.group(2))) if m else None
    except Exception:
        return None


def cov_run(name, params, sources):
    """Build the testbench with Verilator coverage and run it. Returns (ok, message, dat path)."""
    wd = WORK / "cov" / name
    wd.mkdir(parents=True, exist_ok=True)
    h = hashlib.sha1()
    for f in list(sources) + [TB]:
        h.update(Path(f).read_bytes())
    h.update(repr(sorted(params.items())).encode())
    h.update(SIM_MAIN.encode())
    key = h.hexdigest()
    dat, keyf = wd / "coverage.dat", wd / "key.txt"
    if dat.exists() and keyf.exists() and keyf.read_text() == key:
        return True, "cached", dat
    if dat.exists():
        dat.unlink()
    (wd / "sim_main.cpp").write_text(SIM_MAIN)
    cmd = ["verilator", "--cc", "--exe", "--build", "--timing", "--coverage-line", "--coverage-toggle",
           "-j", "0", "-Wno-fatal", "-Wno-lint", "-Wno-style", "-Wno-WIDTH", "-Wno-CASEINCOMPLETE",
           "--top-module", TOP]
    cmd += ["-G%s=%s" % (k, v) for k, v in params.items()]
    cmd += ["-Mdir", "obj"] + [Path(x).as_posix() for x in sources] + [TB.as_posix(), "sim_main.cpp"]
    rc, out = sh(cmd, wd)
    if rc != 0:
        return False, "Verilator build failed:\n" + tail(out, 20), None
    rc, out = sh([str(wd / "obj" / ("V" + TOP))], wd)
    if "TB RESULT: PASS" not in out:
        return False, "testbench did not PASS under Verilator:\n" + tail(out, 12), None
    if not dat.exists():
        return False, "no coverage.dat written", None
    keyf.write_text(key)
    return True, "built", dat


def load_dat(path):
    pts = {}
    for l in open(path, errors="replace"):
        if not l.startswith("C '"):
            continue
        m = re.match(r"C '(.*)' (\d+)\s*$", l.rstrip("\n"))
        if not m:
            continue
        f = {}
        for part in m.group(1).split("\x01")[1:]:
            k, _, v = part.partition("\x02")
            f[k] = v
        # Verilator gives every parameter value its own page name (module__F1, module__V0_H0);
        # strip that so the same RTL line is one point across scenarios.
        f["page"] = re.sub(r"__[A-Za-z0-9]+(?:_[A-Za-z0-9]+)*$", "", f.get("page", ""))
        key = tuple(sorted(f.items()))
        pts[key] = pts.get(key, 0) + int(m.group(2))
    return pts


def merge_cov(dats):
    merged = {}
    for d in dats:
        for k, c in load_dat(d).items():
            merged[k] = merged.get(k, 0) + c
    rows, line_holes, tog = {}, [], {}
    for k, c in merged.items():
        f = dict(k)
        name = f.get("f", "").replace("\\", "/").split("/")[-1]
        if name.startswith("tb_"):
            continue
        page = f.get("page", "")
        typ = "line" if page.startswith("v_line") else ("toggle" if page.startswith("v_toggle") else None)
        if typ is None:
            continue
        r = rows.setdefault(name, {"line": [0, 0], "toggle": [0, 0]})
        r[typ][1] += 1
        if c > 0:
            r[typ][0] += 1
        elif typ == "line":
            line_holes.append((name, int(f.get("l", "0"))))
        else:
            sig = re.sub(r"\[.*", "", f.get("o", "?"))
            t = tog.setdefault((name, sig), [0, 0])
            t[0] += 1
    return rows, sorted(set(line_holes)), tog


def source_line(fname, lineno):
    for d in (RTL, IP / "nexa_common" / "rtl", IP / "nexa_bus" / "nexa_axi" / "rtl", IP / "nexa_bus" / "axi" / "rtl"):
        p = d / fname
        if p.exists():
            ls = p.read_text(errors="replace").splitlines()
            if 0 < lineno <= len(ls):
                return ls[lineno - 1].strip()
    return ""


def run_coverage(all_scen, min_line):
    ver = verilator_version()
    if not ver or ver[0] < 5:
        print("\nCOVERAGE : skipped - needs Verilator >= 5 and verilator_coverage "
              "(Ubuntu/WSL: sudo apt install verilator)")
        return None, True
    print("\nCoverage  : Verilator %d.%d, %s" % (ver[0], ver[1], "all scenarios" if all_scen else "%d scenarios" % len(COV_SCENARIOS)))
    allsc = dict(scenarios(False))
    names = [n for n, _ in scenarios(False)] if all_scen else COV_SCENARIOS
    srcs = rtl_sources()
    dats = []
    for n in names:
        t0 = time.time()
        ok, msg, dat = cov_run(n, allsc[n], srcs)
        print("  %-40s %s (%.0fs)" % (n, "OK " + msg if ok else "FAILED", time.time() - t0))
        if not ok:
            print(msg)
            return None, False
        dats.append(dat)
    rows, line_holes, tog = merge_cov(dats)
    lines = ["# NEXA camera interface - RTL code coverage", "",
             "Merged over %d scenarios (Verilator line + toggle coverage, testbench excluded)." % len(dats), "",
             "| file | line points | line % | toggle bits | toggle % |", "|---|---|---|---|---|"]
    tl = [0, 0]
    tt = [0, 0]
    print("\n  %-20s %-16s %-16s" % ("file", "line coverage", "toggle coverage"))
    for n, r in sorted(rows.items()):
        l, t = r["line"], r["toggle"]
        pl, pt = 100.0 * l[0] / max(l[1], 1), 100.0 * t[0] / max(t[1], 1)
        print("  %-20s %3d/%-3d %5.1f%%   %4d/%-4d %5.1f%%" % (n, l[0], l[1], pl, t[0], t[1], pt))
        lines.append("| %s | %d / %d | %.1f%% | %d / %d | %.1f%% |" % (n, l[0], l[1], pl, t[0], t[1], pt))
        tl[0] += l[0]; tl[1] += l[1]; tt[0] += t[0]; tt[1] += t[1]
    pl, pt = 100.0 * tl[0] / max(tl[1], 1), 100.0 * tt[0] / max(tt[1], 1)
    print("  %-20s %3d/%-3d %5.1f%%   %4d/%-4d %5.1f%%" % ("TOTAL", tl[0], tl[1], pl, tt[0], tt[1], pt))
    lines.append("| **TOTAL** | %d / %d | **%.1f%%** | %d / %d | **%.1f%%** |" % (tl[0], tl[1], pl, tt[0], tt[1], pt))
    lines += ["", "## Line points never executed (%d)" % len(line_holes), ""]
    print("\n  Line points never executed: %d" % len(line_holes))
    for n, ln in line_holes:
        txt = source_line(n, ln)
        print("    %s:%d   %s" % (n, ln, txt))
        lines.append("- `%s:%d`  `%s`" % (n, ln, txt))
    lines += ["", "## Toggle bits never seen to change, by signal", "",
              "Wide counters, unused upper address bits and constant response bits typically fall here.", "",
              "| file | signal | bits not toggled |", "|---|---|---|"]
    for (n, sig), v in sorted(tog.items()):
        lines.append("| %s | %s | %d |" % (n, sig, v[0]))
    (REPORT / "coverage.md").write_text("\n".join(lines) + "\n", newline="\n")
    good = pl >= min_line
    print("\n  line coverage %.1f%% (required >= %.1f%%): %s" % (pl, min_line, "OK" if good else "BELOW THRESHOLD"))
    print("  report: %s" % (REPORT / "coverage.md"))
    return (pl, pt), good


# ------------------------------------------------------------------------------
# scenarios
# ------------------------------------------------------------------------------
POLS = [(1, 1), (0, 1), (1, 0), (0, 0)]
RATIOS = [("clk50_pclk100", {"PCLK_HALF": 5}),
          ("clk100_pclk25", {"CLK_HALF": 5}),
          ("clk50_pclk_odd", {"PCLK_HALF": 7, "PCLK_PHASE": 3}),
          ("clk_eq_pclk", {"PCLK_HALF": 10, "PCLK_PHASE": 4})]


def scenarios(quick):
    full = []
    for fmt in (0, 1, 2):
        for vs, hr in POLS:
            full.append(("fmt%d_vsync_blank%d_href_active%d" % (fmt, vs, hr),
                         {"FMT": fmt, "VSYNC_BLANK_LEVEL": vs, "HREF_ACTIVE_LEVEL": hr}))
    for fmt in (0, 1, 2):
        for nm, pr in RATIOS:
            d = {"FMT": fmt}
            d.update(pr)
            full.append(("fmt%d_%s" % (fmt, nm), d))
    for fifo in (3, 4, 8):
        for fmt in (0, 1, 2):
            full.append(("fmt%d_fifo_addr_w%d" % (fmt, fifo), {"FMT": fmt, "FIFO_ADDR_W": fifo}))
    for fmt in (0, 1, 2):
        full.append(("fmt%d_raw_X_regs" % fmt, {"FMT": fmt, "CLEAN_X": 0}))
    if not quick:
        return full
    keep = {"fmt0_vsync_blank1_href_active1", "fmt1_vsync_blank1_href_active1",
            "fmt2_vsync_blank1_href_active1", "fmt0_vsync_blank0_href_active0",
            "fmt1_vsync_blank1_href_active0", "fmt2_clk50_pclk100",
            "fmt1_fifo_addr_w4", "fmt0_raw_X_regs"}
    return [s for s in full if s[0] in keep]


# ------------------------------------------------------------------------------
# fault injection
# ------------------------------------------------------------------------------
MUTATIONS = [
    ("M01 YUYV keeps the chroma bytes",        "nexa_dvp_rx.v", "1:       px_v_q <= ~phase_q;", "1:       px_v_q <= phase_q;", {"FMT": 1}),
    ("M02 partial last word padded with ones", "nexa_dvp_rx.v", "pad_v ? {PIX_W{1'b0}} : px_d_q", "pad_v ? {PIX_W{1'b1}} : px_d_q", {}),
    ("M03 capture ignores EN",                 "nexa_dvp_rx.v", "wire arm    = fs & en_i & ~run_q;", "wire arm    = fs & ~run_q;", {}),
    ("M04 SIZE_ERR compare disabled",          "nexa_cam_if.v", "size_ne_q <= (last_pix_q != exp_q);", "size_ne_q <= 1'b0;", {}),
    ("M05 W1C clears DONE on any write",       "nexa_cam_if.v", "(done_q     & ~(wr_status & reg_wdata[1]))", "(done_q     & ~wr_status)", {}),
    ("M06 FRAME_CNT never increments",         "nexa_cam_if.v", "fcnt_q <= fcnt_q + 16'd1;", "fcnt_q <= fcnt_q;", {}),
    ("M07 DATA reads FIFO in stream mode",     "nexa_cam_if.v", "reg_rdata = (fifo_vld & ~src_q) ? fifo_rdata[31:0] : 32'd0;", "reg_rdata = fifo_vld ? fifo_rdata[31:0] : 32'd0;", {}),
    ("M08 overflow flag never set",            "nexa_cam_if.v", "wire ev_ovf  = drop_p;", "wire ev_ovf  = 1'b0;", {}),
    ("M09 EXP_PIX ignores wstrb[1]",           "nexa_cam_if.v", "if (reg_wstrb[1]) exp_q[15:8]", "if (1'b1) exp_q[15:8]", {}),
    ("M10 LAST flag never set",                "nexa_dvp_rx.v", "wr_last_o  <= emit_fin;", "wr_last_o  <= 1'b0;", {}),
    ("M11 irq ignores IRQ_EN",                 "nexa_cam_if.v", "irq_o <= irq_en_q & (done_q", "irq_o <= 1'b1 & (done_q", {}),
    ("M12 pixel lane order reversed",          "nexa_dvp_rx.v", "wire [31:0]         pk_w  = {in_d, sh_q[31:PIX_W]};", "wire [31:0]         pk_w  = {sh_q[31-PIX_W:0], in_d};", {}),
    ("M13 EN not cleared after one frame",     "nexa_cam_if.v", "if (ev_done && !cont_q) en_q <= 1'b0;", "", {}),
    ("M14 capture may start mid-frame",        "nexa_dvp_rx.v", "wire arm    = fs & en_i & ~run_q;", "wire arm    = en_i & ~blank & ~run_q;", {}),
    ("M15 RGB565 byte order swapped",          "nexa_dvp_rx.v", "px_d_q <= {hi_q, d_r};", "px_d_q <= {d_r, hi_q};", {"FMT": 2}),
    ("M16 EXP_PIX reset value wrong",          "nexa_cam_if.v", "exp_q      <= EXP_DEF;", "exp_q      <= 20'd1;", {}),
    ("M17 SIZE_ERR W1C also clears OVERFLOW",  "nexa_cam_if.v", "(ovf_q      & ~(wr_status & reg_wdata[2]))", "(ovf_q      & ~(wr_status & (reg_wdata[2] | reg_wdata[3])))", {}),
    ("M18 pixel counter truncated to 10 bits", "nexa_dvp_rx.v", "last_pix_o       <= pix_cnt_q;", "last_pix_o       <= {{(PIXCNT_W-10){1'b0}}, pix_cnt_q[9:0]};", {}),
]


def make_mutant(idx, fname, old, new):
    src = (RTL / fname).read_text()
    if old not in src:
        return None
    mdir = WORK / ("mut%02d_rtl" % idx)
    mdir.mkdir(parents=True, exist_ok=True)
    out = mdir / fname
    out.write_text(src.replace(old, new, 1), newline="\n")
    return out


# ------------------------------------------------------------------------------
# reporting
# ------------------------------------------------------------------------------
def table(rows, header):
    w = [max(len(str(r[i])) for r in [header] + rows) for i in range(len(header))]
    line = lambda r: "  ".join(str(c).ljust(w[i]) for i, c in enumerate(r))
    return "\n".join([line(header), "  ".join("-" * x for x in w)] + [line(r) for r in rows])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", default="auto", choices=["auto", "questa", "iverilog"])
    ap.add_argument("--quick", action="store_true", help="8 representative scenarios instead of all")
    ap.add_argument("--no-mutation", action="store_true", help="skip the fault-injection runs")
    ap.add_argument("--only-mutation", action="store_true", help="run only the fault-injection runs")
    ap.add_argument("--filter", default="", help="only scenarios / mutations whose name contains this text")
    ap.add_argument("--list", action="store_true", help="list scenarios and exit")
    ap.add_argument("--verbose", action="store_true", help="print every command that is run")
    ap.add_argument("--coverage", action="store_true", help="also measure RTL code coverage (needs Verilator >= 5)")
    ap.add_argument("--coverage-only", action="store_true", help="only the coverage step")
    ap.add_argument("--cov-all", action="store_true", help="coverage over all scenarios (slow) instead of 5")
    ap.add_argument("--cov-min-line", type=float, default=95.0, help="fail if merged line coverage is below this %% (default 95)")
    a = ap.parse_args()
    global VERBOSE
    VERBOSE = a.verbose

    if a.coverage_only:
        a.coverage = True
        a.no_mutation = True
        a.only_mutation = False
    scs = [s for s in scenarios(a.quick) if a.filter in s[0]]
    if a.list:
        for n, p in scs:
            print(n, p)
        return 0

    if a.coverage_only:
        REPORT.mkdir(exist_ok=True)
        WORK.mkdir(exist_ok=True)
        res, good = run_coverage(a.cov_all, a.cov_min_line)
        return 0 if good else 2
    sim = pick_sim(a.sim)
    print("Simulator : %s" % sim.name)
    print("Testbench : %s" % TB)
    REPORT.mkdir(exist_ok=True)
    WORK.mkdir(exist_ok=True)
    t_all = time.time()
    scen_rows, mut_rows, csv_rows = [], [], []
    all_ok = True

    # ---------------- scenarios ----------------
    if not a.only_mutation:
        base = WORK / "base"
        ok, out = sim.prepare(base, rtl_sources())
        if not ok:
            print(tail(out, 40))
            for h in explain(out):
                print("HINT: " + h)
            sys.exit("ERROR: compile failed")
        ok, out = sim.smoke(base)
        if not ok:
            print("ERROR: the simulator started but could not load the testbench:")
            print(tail(out, 40))
            for h in explain(out):
                print("HINT: " + h)
            sys.exit(3)
        print("Preflight : design loads OK")
        print("\nRunning %d scenarios ..." % len(scs))
        for name, params in scs:
            r = run_case(sim, base, params)
            good = (r["tb"] == "PASS" and r["model"] == "OK")
            all_ok &= good
            scen_rows.append([name, r["tb"], r["model"], r["frames"], r["words"], "%.1fs" % r["secs"]])
            csv_rows.append(["scenario", name, r["tb"], r["model"], r["frames"], r["words"], "", ""])
            print("  %-40s TB=%-9s model=%-8s frames=%-3d words=%-4d %s" %
                  (name, r["tb"], r["model"], r["frames"], r["words"], "" if good else "<-- PROBLEM"))
            if not good:
                (REPORT / ("fail_%s.log" % name)).write_text(r["log"])
                for pr in r["problems"]:
                    print("      model: " + pr)
                print("      TB: " + r.get("detail", ""))
                if r["tb"] in ("NO-RESULT", "TIMEOUT") or not r["problems"]:
                    print(tail(r["log"], 12))
                    if r["tb"] == "NO-RESULT":
                        for h in explain(r["log"]):
                            print("      HINT: " + h)

    # ---------------- fault injection ----------------
    caught = 0
    muts = [m for m in MUTATIONS if a.filter in m[0]]
    if not a.no_mutation:
        print("\nInjecting %d bugs into a copy of the RTL ..." % len(muts))
        for i, (name, fname, old, new, params) in enumerate(muts, 1):
            mf = make_mutant(i, fname, old, new)
            if mf is None:
                mut_rows.append([name, "SKIPPED", "-", "pattern not found in the RTL"])
                print("  %-42s SKIPPED (pattern not found - RTL text differs?)" % name)
                all_ok = False
                continue
            wd = WORK / ("mut%02d" % i)
            ok, out = sim.prepare(wd, rtl_sources({fname: mf}))
            if not ok:
                mut_rows.append([name, "COMPILE-ERR", "-", ""])
                print("  %-42s COMPILE ERROR" % name)
                all_ok = False
                continue
            r = run_case(sim, wd, params)
            by_tb = r["tb"] != "PASS"
            by_model = r["model"] != "OK"
            if by_tb or by_model:
                caught += 1
            else:
                all_ok = False
            who = " + ".join([x for x, f in (("testbench", by_tb), ("python model", by_model)) if f]) or "NOT CAUGHT"
            first = ""
            m = re.search(r"FAIL[^\r\n]*", r["log"])
            if m:
                first = m.group(0)[:90]
            mut_rows.append([name, "CAUGHT" if (by_tb or by_model) else "NOT CAUGHT", who, first])
            csv_rows.append(["mutation", name, r["tb"], r["model"], "", "", who, first])
            print("  %-42s %-11s by %s" % (name, "CAUGHT" if (by_tb or by_model) else "NOT CAUGHT", who))

    # ---------------- coverage ----------------
    cov_res = None
    if a.coverage:
        cov_res, cov_good = run_coverage(a.cov_all, a.cov_min_line)
        if not cov_good:
            all_ok = False

    # ---------------- report ----------------
    n_ok = sum(1 for r in scen_rows if r[1] == "PASS" and r[2] == "OK")
    lines = ["# NEXA camera interface - regression report", "",
             "- simulator: %s" % sim.name,
             "- run time: %.0f s" % (time.time() - t_all), ""]
    if scen_rows:
        lines += ["## Scenarios: %d / %d pass (testbench PASS and Python model agrees)" % (n_ok, len(scen_rows)), "",
                  "| scenario | testbench | python model | frames checked | words checked | time |", "|---|---|---|---|---|---|"]
        lines += ["| %s | %s | %s | %s | %s | %s |" % tuple(r) for r in scen_rows]
        lines.append("")
    if mut_rows:
        lines += ["## Fault injection: %d / %d injected bugs caught" % (caught, len(mut_rows)), "",
                  "| injected bug | result | detected by | first message |", "|---|---|---|---|"]
        lines += ["| %s | %s | %s | %s |" % tuple(r) for r in mut_rows]
        lines.append("")
    if cov_res:
        lines += ["## RTL code coverage (merged)", "",
                  "- line coverage: %.1f%%" % cov_res[0], "- toggle coverage: %.1f%%" % cov_res[1],
                  "- details: coverage.md", ""]
    (REPORT / "report.md").write_text("\n".join(lines), newline="\n")
    with open(REPORT / "results.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["kind", "name", "testbench", "python_model", "frames", "words", "detected_by", "first_message"])
        w.writerows(csv_rows)

    print("\n" + "=" * 70)
    if scen_rows:
        print("Scenarios       : %d / %d pass" % (n_ok, len(scen_rows)))
    if mut_rows:
        print("Injected bugs   : %d / %d caught" % (caught, len(mut_rows)))
    print("Report          : %s" % (REPORT / "report.md"))
    print("RESULT          : %s" % ("ALL GOOD" if all_ok else "PROBLEMS FOUND (see above)"))
    print("=" * 70)
    return 0 if all_ok else 2


if __name__ == "__main__":
    sys.exit(main())
