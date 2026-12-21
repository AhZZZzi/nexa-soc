#!/usr/bin/env python3
"""Regression + RTL mutation checks for ip/nexa_debug."""

import os
import subprocess
import sys
import tempfile

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
IP_DIR = os.path.dirname(SCRIPT_DIR)
ROOT_DIR = os.path.abspath(os.path.join(IP_DIR, "..", ".."))
RTL_PATH = os.path.join(IP_DIR, "rtl", "nexa_debug.v")
CDC_PATH = os.path.join(ROOT_DIR, "ip", "nexa_common", "rtl", "nexa_cdc_sync.v")
TB_PATH = os.path.join(IP_DIR, "tb", "tb_nexa_debug.v")

MUTATIONS = [
    ("M01", "SOF header check disabled (noise executes)",
     "if (rx_vld_q && !rx_fe_q && (rx_sh_q == SOF_BYTE))",
     "if (rx_vld_q && !rx_fe_q)"),
    ("M02", "Write byte strobe forced to 4'hF",
     "strb_q <= rx_sh_q[3:0];",
     "strb_q <= 4'hF;"),
    ("M03", "RDBLK 4KB boundary split disabled",
     "wire [7:0]  ar_beats_m1    = ({2'b00, burst_cap16} <= words_to_4k_m1)",
     "wire [7:0]  ar_beats_m1    = (1'b1) // MUTATED"),
    ("M04", "RDBLK word address fails to advance",
     "addr_q <= addr_q + 32'd4;",
     "addr_q <= addr_q;"),
    ("M05", "CPU halt request ignored",
     "cpu_halt_req_o <= rx_sh_q[0];",
     "cpu_halt_req_o <= 1'b0;"),
    ("M06", "AXI error response not flagged",
     "if (m_rresp != 2'b00) axi_err_q <= 1'b1;",
     "if (1'b0) axi_err_q <= 1'b1;"),
    ("M07", "Runtime CFG_BAUD divider update skipped",
     "bit_div_q <= (data_q[15:0] < 16'd15) ? 16'd15 : data_q[15:0];",
     "bit_div_q <= bit_div_q;"),
    ("M08", "Unsupported burst cmd accepted when HAS_BURST=0",
     "OP_WRBLK:    st_q <= HAS_BST ? S_GET_LEN : S_TX_ERR;",
     "OP_WRBLK:    st_q <= S_GET_LEN;"),
]


def run_rtl(rtl_file):
    with tempfile.NamedTemporaryFile(suffix=".vvp", delete=False) as tf:
        vvp = tf.name
    try:
        comp = subprocess.run(
            ["iverilog", "-g2005", f"-I{ROOT_DIR}/ip/nexa_common/rtl",
             "-o", vvp, CDC_PATH, rtl_file, TB_PATH],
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
