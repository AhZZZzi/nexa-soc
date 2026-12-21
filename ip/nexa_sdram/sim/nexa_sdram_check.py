#!/usr/bin/env python3
"""Regression + RTL mutation checks for ip/nexa_sdram."""

import os
import subprocess
import sys
import tempfile

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
IP_DIR = os.path.dirname(SCRIPT_DIR)
ROOT_DIR = os.path.abspath(os.path.join(IP_DIR, "..", ".."))
RTL_PATH = os.path.join(IP_DIR, "rtl", "nexa_sdram.v")
MDL_PATH = os.path.join(IP_DIR, "tb", "nexa_sdram_model.v")
TB_PATH = os.path.join(IP_DIR, "tb", "tb_nexa_sdram.v")

MUTATIONS = [
    ("M01", "Init LOAD_MODE_REG skipped",
     "{sdram_cs_n_o, sdram_ras_n_o, sdram_cas_n_o, sdram_we_n_o} <= CMD_MRS;",
     "{sdram_cs_n_o, sdram_ras_n_o, sdram_cas_n_o, sdram_we_n_o} <= CMD_NOP;"),
    ("M02", "Write DQM byte masking forced unmasked (0)",
     "sdram_dqm_o   <= cur_dqm_w;",
     "sdram_dqm_o   <= {DQ_BYTES{1'b0}};"),
    ("M03", "Write DQ OE disabled during WRITE",
     "sdram_dq_oe_o <= 1'b1;",
     "sdram_dq_oe_o <= 1'b0;"),
    ("M04", "Row boundary check forced true (skips PRE+ACT on bank cross)",
     "wire same_row_nxt_w = !nxt_oob_w && (nxt_bank_w == cur_bank_w) && (nxt_row_w == cur_row_w);",
     "wire same_row_nxt_w = !nxt_oob_w;"),
    ("M05", "Read CAS wait skipped for CL=3",
     "wait_q <= W_CAS;",
     "wait_q <= 16'd1; if (1'b0) //"),
    ("M06", "OOB range check disabled (SLVERR suppressed)",
     "localparam [ADDR_W-1:0] OOB_MASK  = WIN_MASK & ~PHY_MASK;",
     "localparam [ADDR_W-1:0] OOB_MASK  = {ADDR_W{1'b0}};"),
    ("M07", "Periodic AUTO_REFRESH command disabled",
     "{sdram_cs_n_o, sdram_ras_n_o, sdram_cas_n_o, sdram_we_n_o} <= CMD_REF;\n                    ref_pend_q        <= 1'b0;",
     "{sdram_cs_n_o, sdram_ras_n_o, sdram_cas_n_o, sdram_we_n_o} <= CMD_NOP;\n                    ref_pend_q        <= 1'b0;"),
    ("M08", "Write address fails to advance inside burst",
     "else if ((st_q == S_WR_DRV) && ((SUB_BEATS == 1) || sub_q) && !wlast_q) begin",
     "else if (1'b0) begin"),
]


def run_rtl(rtl_file):
    with tempfile.NamedTemporaryFile(suffix=".vvp", delete=False) as tf:
        vvp = tf.name
    try:
        comp = subprocess.run(
            ["iverilog", "-g2005", "-o", vvp, rtl_file, MDL_PATH, TB_PATH],
            capture_output=True, text=True, check=False
        )
        if comp.returncode != 0:
            return False, comp.stdout + comp.stderr
        sim = subprocess.run(["vvp", vvp], capture_output=True, text=True, timeout=30, check=False)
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
