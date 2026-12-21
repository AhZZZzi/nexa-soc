#!/usr/bin/env python3
"""
NEXA-SoC | openlane_gate_level.py
Synthesize one or all IP blocks with OpenLane configs into Sky130 standard-cell
gate-level Verilog netlists (ip/<block>/openlane/gate_level/<top>.nl.v) and
cell/area reports (ip/<block>/openlane/gate_level/<top>.stat.txt).

Usage (from WSL / Linux):
  python3 scripts/openlane_gate_level.py --block nexa_pwm
  python3 scripts/openlane_gate_level.py --all
"""
import argparse
import glob
import json
import os
import re
import subprocess
import sys
import tempfile
import time


DEFAULT_LIB = os.path.expanduser(
    "~/.volare/sky130A/libs.ref/sky130_fd_sc_hd/lib/sky130_fd_sc_hd__tt_025C_1v80.lib"
)


def synth_block(repo_root: str, cfg_path: str, lib_path: str) -> dict:
    block = os.path.basename(os.path.dirname(os.path.dirname(cfg_path)))
    ol_dir = os.path.dirname(cfg_path)
    with open(cfg_path, "r", encoding="utf-8") as f:
        cfg = json.load(f)
    top = cfg["DESIGN_NAME"]

    vfiles = []
    for item in cfg["VERILOG_FILES"]:
        rel = item[5:] if item.startswith("dir::") else item
        p = os.path.normpath(os.path.join(ol_dir, rel))
        if "*" in p:
            vfiles.extend(sorted(glob.glob(p)))
        else:
            vfiles.append(p)
    seen = set()
    vfiles_uniq = []
    for vf in vfiles:
        if vf not in seen:
            seen.add(vf)
            vfiles_uniq.append(vf)

    incdirs = []
    for item in cfg.get("VERILOG_INCLUDE_DIRS", []):
        rel = item[5:] if item.startswith("dir::") else item
        incdirs.append(os.path.normpath(os.path.join(ol_dir, rel)))
    if not incdirs:
        incdirs = [os.path.join(repo_root, "ip", "nexa_common", "rtl")]

    gl_dir = os.path.join(ol_dir, "gate_level")
    os.makedirs(gl_dir, exist_ok=True)
    nl_out = os.path.join(gl_dir, f"{top}.nl.v")
    rpt_out = os.path.join(gl_dir, f"{top}.stat.txt")
    err_out = os.path.join(gl_dir, f"{top}.err.log")
    if os.path.exists(err_out):
        os.remove(err_out)

    inc_flags = " ".join(f"-I{d}" for d in incdirs)
    ys_lines = [f"read_verilog -sv {inc_flags} {vf}" for vf in vfiles_uniq]
    ys_lines += [
        f"hierarchy -check -top {top}",
        f"synth -top {top} -flatten",
        f"dfflibmap -liberty {lib_path}",
        f"abc -liberty {lib_path}",
        "opt_clean -purge",
        f"write_verilog -noattr -noexpr {nl_out}",
        f"stat -liberty {lib_path}",
    ]

    with tempfile.NamedTemporaryFile("w", suffix=".ys", delete=False, encoding="utf-8") as tf:
        tf.write("\n".join(ys_lines) + "\n")
        ys_path = tf.name

    t0 = time.time()
    proc = subprocess.run(
        ["yosys", "-s", ys_path],
        capture_output=True,
        text=True,
        timeout=600,
    )
    dt = time.time() - t0
    os.unlink(ys_path)

    cells = None
    dffs = 0
    area = None
    latches = 0
    status = "OK" if proc.returncode == 0 and os.path.exists(nl_out) else "FAIL"
    if status == "OK":
        idx = proc.stdout.find("=== ")
        stat_txt = proc.stdout[idx:] if idx >= 0 else proc.stdout[-4000:]
        with open(rpt_out, "w", encoding="utf-8") as rf:
            rf.write(stat_txt)
        m_cells = re.search(r"Number of cells:\s+(\d+)", stat_txt)
        if m_cells:
            cells = int(m_cells.group(1))
        m_area = re.search(r"Chip area for module [^:]+:\s+([0-9.]+)", stat_txt)
        if m_area:
            area = float(m_area.group(1))
        for line in stat_txt.splitlines():
            m_dff = re.match(r"\s+sky130_fd_sc_hd__(?:df\w+|dfr\w+|dfs\w+)\s+(\d+)", line)
            if m_dff:
                dffs += int(m_dff.group(1))
            m_lat = re.match(r"\s+(?:\$dlatch\w*|sky130_fd_sc_hd__dl\w+)\s+(\d+)", line)
            if m_lat:
                latches += int(m_lat.group(1))
    else:
        with open(err_out, "w", encoding="utf-8") as ef:
            ef.write(proc.stdout + "\n" + proc.stderr)

    return {
        "block": block,
        "top": top,
        "status": status,
        "cells": cells,
        "dffs": dffs,
        "latches": latches,
        "area_um2": area,
        "time_s": round(dt, 2),
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--block", help="Single IP block directory name (e.g. nexa_pwm)")
    parser.add_argument("--all", action="store_true", help="Synthesize all ip/*/openlane/config.json")
    parser.add_argument("--lib", default=DEFAULT_LIB, help="Path to Sky130 liberty file")
    args = parser.parse_args()

    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    if not os.path.exists(args.lib):
        print(f"ERROR: Liberty file not found: {args.lib}", file=sys.stderr)
        return 1

    if args.block:
        configs = [os.path.join(repo_root, "ip", args.block, "openlane", "config.json")]
        if not os.path.exists(configs[0]):
            print(f"ERROR: Config not found: {configs[0]}", file=sys.stderr)
            return 1
    elif args.all:
        configs = sorted(glob.glob(os.path.join(repo_root, "ip", "*", "openlane", "config.json")))
    else:
        parser.print_help()
        return 1

    rc = 0
    for cfg_path in configs:
        r = synth_block(repo_root, cfg_path, args.lib)
        if r["status"] != "OK":
            rc = 1
        print(
            f"{r['block']:16s} | {r['top']:22s} | {r['status']:4s} | "
            f"cells={str(r['cells']):>6s} | dff={r['dffs']:>5d} | "
            f"lat={r['latches']} | area={str(r['area_um2']):>10s} | {r['time_s']:.2f}s",
            flush=True,
        )
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
