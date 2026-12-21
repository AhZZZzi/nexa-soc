#!/usr/bin/env python3
"""Regression + RTL mutation checks for ip/nexa_position."""

import os
import subprocess
import sys
import tempfile

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
IP_DIR = os.path.dirname(SCRIPT_DIR)
ROOT_DIR = os.path.abspath(os.path.join(IP_DIR, "..", ".."))
RTL_PATH = os.path.join(IP_DIR, "rtl", "nexa_position.v")
REGIF_PATH = os.path.join(ROOT_DIR, "ip", "nexa_bus", "nexa_apb", "rtl", "nexa_apb_regif.v")
TB_PATH = os.path.join(IP_DIR, "tb", "tb_nexa_position.v")

MUTATIONS = [
    ("M01", "RC deadband bypassed",
     "if (d > db_s)       apply_db = d - db_s;",
     "if (1'b1)           apply_db = d;"),
    ("M02", "Y velocity -> roll tilt sign inverted",
     "mul_b_q    <= -kp_vel_xy_q; // FLU: +Y accel -> negative roll angle",
     "mul_b_q    <= kp_vel_xy_q;  // MUTATED sign"),
    ("M03", "ALT_HOLD uses raw RC throttle instead of Z PD",
     "thr_o    <= thr_pd_q;",
     "thr_o    <= thr_rc_run_q;"),
    ("M04", "Failsafe HOLD auto-latch skipped",
     "pos_sp_q[i] <= state_valid_i ? $signed(pos_i[i*16 +: 16]) : pos_in_q[i];",
     "pos_sp_q[i] <= pos_sp_q[i];"),
    ("M05", "LAND touchdown cut ignored",
     "else if (landed_ev) begin",
     "else if (1'b0) begin"),
    ("M06", "Failsafe KILL output zeroing disabled",
     "wire       fs_kill_w   = (fs_act_eff == 2'd3);",
     "wire       fs_kill_w   = 1'b0;"),
    ("M07", "Config unlocked while BUSY",
     "end else if (st_q == S_IDLE) begin",
     "end else if (1'b1) begin"),
    ("M08", "PSLVERR on RO RATE_SP write suppressed",
     "reg_rdata = {{16{rd_rsp_w[15]}}, rd_rsp_w};\n            reg_err   = reg_pwrite;",
     "reg_rdata = {{16{rd_rsp_w[15]}}, rd_rsp_w};\n            reg_err   = 1'b0;"),
]


def run_rtl(rtl_file):
    with tempfile.NamedTemporaryFile(suffix=".vvp", delete=False) as tf:
        vvp = tf.name
    try:
        comp = subprocess.run(
            ["iverilog", "-g2005", f"-I{ROOT_DIR}/ip/nexa_common/rtl",
             "-o", vvp, REGIF_PATH, rtl_file, TB_PATH],
            capture_output=True, text=True, check=False
        )
        if comp.returncode != 0:
            return False, comp.stdout + comp.stderr
        sim = subprocess.run(["vvp", vvp], capture_output=True, text=True, timeout=20, check=False)
        out = sim.stdout + sim.stderr
        return (sim.returncode == 0 and "TB RESULT: PASS" in out), out
    finally:
        if os.path.exists(vvp):
            os.remove(vvp)


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "mutate"
    if mode in ("sim", "all"):
        ok, out = run_rtl(RTL_PATH)
        print(out)
        if not ok:
            sys.exit(1)
        if mode == "sim":
            return

    ok, out = run_rtl(RTL_PATH)
    print(f"baseline (unmodified RTL) ... {'PASS' if ok else 'FAIL'}")
    if not ok:
        print(out)
        sys.exit(1)

    with open(RTL_PATH, "r", encoding="utf-8") as f:
        src = f.read()

    caught = 0
    for mid, desc, pat, rep in MUTATIONS:
        if pat not in src:
            print(f"{mid}  {desc:<52} PATTERN MISSING")
            continue
        mutated = src.replace(pat, rep, 1)
        with tempfile.NamedTemporaryFile("w", suffix=".v", delete=False, encoding="utf-8") as tf:
            tf.write(mutated)
            mpath = tf.name
        try:
            passed, mout = run_rtl(mpath)
        finally:
            if os.path.exists(mpath):
                os.remove(mpath)
        fails = sum(1 for ln in mout.splitlines() if "FAIL:" in ln)
        if not passed:
            caught += 1
            print(f"{mid}  {desc:<52} CAUGHT  {fails} failing checks")
        else:
            print(f"{mid}  {desc:<52} MISSED")

    print(f"\n{caught}/{len(MUTATIONS)} injected bugs caught")
    sys.exit(0 if caught == len(MUTATIONS) else 1)


if __name__ == "__main__":
    main()
