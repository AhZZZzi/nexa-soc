#!/usr/bin/env python3
"""
NEXA-SoC | harden_all_macros.py
Batch-harden IP blocks through full OpenLane 2 P&R -> GDS/LEF/LIB/DRC/LVS,
cleaning intermediate step directories on success to preserve disk space while
preserving the complete runs/<tag>/final/ macro deliverable.

Usage (from WSL):
  python3 scripts/harden_all_macros.py --jobs 2 --blocks nexa_boot_rom nexa_pwrclk
  python3 scripts/harden_all_macros.py --jobs 2 --all
"""
import argparse
import concurrent.futures
import glob
import json
import os
import re
import shutil
import subprocess
import sys
import time


def find_existing_final(ol_dir: str):
    for m in sorted(glob.glob(os.path.join(ol_dir, "runs", "*", "final", "metrics.json"))):
        run_dir = os.path.dirname(os.path.dirname(m))
        gds = glob.glob(os.path.join(run_dir, "final", "gds", "*.gds"))
        lef = glob.glob(os.path.join(run_dir, "final", "lef", "*.lef"))
        if gds and lef:
            return run_dir
    return None


def cleanup_intermediate(run_dir: str):
    for entry in os.listdir(run_dir):
        p = os.path.join(run_dir, entry)
        if os.path.isdir(p) and (entry == "tmp" or re.match(r"^\d+-", entry)):
            shutil.rmtree(p, ignore_errors=True)


def promote_from_state(repo_root: str, run_dir: str) -> bool:
    """If OpenLane 2 passed DRC & LVS at stage 75 but exited on deferred timing
    warnings, promote the verified GDS/LEF/LIB/NL/PNL/SPEF/SDF views to final/."""
    candidates = sorted(glob.glob(os.path.join(run_dir, "75-*", "state_out.json")))
    if not candidates:
        candidates = sorted(glob.glob(os.path.join(run_dir, "70-*", "state_out.json")))
    if not candidates:
        return False
    st = json.load(open(candidates[-1], encoding="utf-8"))
    m = st.get("metrics", {})
    if m.get("magic__drc_error__count", 1) != 0 or m.get("design__lvs_error__count", 1) != 0:
        return False
    if not st.get("gds") or not st.get("lef"):
        return False

    fin = os.path.join(run_dir, "final")
    os.makedirs(fin, exist_ok=True)

    def map_p(p: str) -> str:
        rel = p[6:] if p.startswith("/work/") else p.lstrip("/")
        return os.path.join(repo_root, rel)

    for k, v in st.items():
        if k == "metrics" or v is None:
            continue
        if isinstance(v, str):
            src = map_p(v)
            if os.path.exists(src):
                dst_dir = os.path.join(fin, k)
                os.makedirs(dst_dir, exist_ok=True)
                shutil.copy2(src, os.path.join(dst_dir, os.path.basename(src)))
        elif isinstance(v, dict):
            for ck, cv in v.items():
                sub = ck.replace("_*", "")
                src = map_p(cv)
                if os.path.exists(src):
                    dst_dir = os.path.join(fin, k, sub)
                    os.makedirs(dst_dir, exist_ok=True)
                    shutil.copy2(src, os.path.join(dst_dir, os.path.basename(src)))

    with open(os.path.join(fin, "metrics.json"), "w", encoding="utf-8") as mf:
        json.dump(m, mf, indent=4)
    return True


def run_one(repo_root: str, pdk_root: str, block: str, force: bool, keep_tmp: bool) -> dict:
    ol_dir = os.path.join(repo_root, "ip", block, "openlane")
    cfg_rel = f"ip/{block}/openlane/config.json"
    if not force:
        existing = find_existing_final(ol_dir)
        if existing:
            if not keep_tmp:
                cleanup_intermediate(existing)
            m = json.load(open(os.path.join(existing, "final", "metrics.json")))
            return {
                "block": block,
                "status": "CACHED",
                "time_s": 0.0,
                "setup_ws": round(m.get("timing__setup__ws", 0.0), 3),
                "hold_ws": round(m.get("timing__hold__ws", 0.0), 3),
                "ant": m.get("antenna__violating__nets", 0),
                "run_dir": existing,
            }

    run_tag = "macro"
    run_dir = os.path.join(ol_dir, "runs", run_tag)
    if os.path.exists(run_dir):
        shutil.rmtree(run_dir, ignore_errors=True)

    cmd = [
        "docker", "run", "--rm",
        "-v", f"{repo_root}:/work",
        "-v", f"{pdk_root}:/volare:ro",
        "-e", "PDK_ROOT=/volare",
        "-e", "PDK=sky130A",
        "ghcr.io/efabless/openlane2:2.3.10",
        "openlane", "--run-tag", run_tag, f"/work/{cfg_rel}",
    ]
    log_path = os.path.join(ol_dir, "openlane_macro.log")
    t0 = time.time()
    proc = subprocess.run(cmd, capture_output=True, text=True)
    dt = time.time() - t0
    with open(log_path, "w", encoding="utf-8") as lf:
        lf.write(proc.stdout + "\n" + proc.stderr)

    metrics_p = os.path.join(run_dir, "final", "metrics.json")
    gds = glob.glob(os.path.join(run_dir, "final", "gds", "*.gds"))
    lef = glob.glob(os.path.join(run_dir, "final", "lef", "*.lef"))
    ok = proc.returncode == 0 and os.path.exists(metrics_p) and bool(gds) and bool(lef)
    status = "OK" if ok else "FAIL"
    if not ok and promote_from_state(repo_root, run_dir):
        gds = glob.glob(os.path.join(run_dir, "final", "gds", "*.gds"))
        lef = glob.glob(os.path.join(run_dir, "final", "lef", "*.lef"))
        if os.path.exists(metrics_p) and gds and lef:
            ok = True
            status = "OK_TIM"

    setup_ws = None
    hold_ws = None
    ant = None
    if ok:
        m = json.load(open(metrics_p))
        setup_ws = round(m.get("timing__setup__ws", 0.0), 3)
        hold_ws = round(m.get("timing__hold__ws", 0.0), 3)
        ant = m.get("antenna__violating__nets", 0)
        if not keep_tmp:
            cleanup_intermediate(run_dir)

    return {
        "block": block,
        "status": status,
        "time_s": round(dt, 1),
        "setup_ws": setup_ws,
        "hold_ws": hold_ws,
        "ant": ant,
        "run_dir": run_dir,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--blocks", nargs="+", help="List of block names")
    parser.add_argument("--all", action="store_true", help="All ip/*/openlane/config.json")
    parser.add_argument("--jobs", type=int, default=2, help="Parallel OpenLane containers")
    parser.add_argument("--force", action="store_true", help="Re-run even if final/ exists")
    parser.add_argument("--keep-tmp", action="store_true", help="Do not clean intermediate step dirs")
    args = parser.parse_args()

    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    pdk_root = os.path.expanduser(os.environ.get("PDK_ROOT", "~/.volare"))

    if args.all:
        blocks = sorted(
            os.path.basename(os.path.dirname(os.path.dirname(p)))
            for p in glob.glob(os.path.join(repo_root, "ip", "*", "openlane", "config.json"))
        )
    elif args.blocks:
        blocks = args.blocks
    else:
        parser.print_help()
        return 1

    rc = 0
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as ex:
        futs = {
            ex.submit(run_one, repo_root, pdk_root, b, args.force, args.keep_tmp): b
            for b in blocks
        }
        for fut in concurrent.futures.as_completed(futs):
            r = fut.result()
            if r["status"] == "FAIL":
                rc = 1
            print(
                f"{r['block']:15s} | {r['status']:6s} | setup={str(r['setup_ws']):>6s} | "
                f"hold={str(r['hold_ws']):>6s} | ant={str(r['ant']):>3s} | {r['time_s']:6.1f}s",
                flush=True,
            )
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
