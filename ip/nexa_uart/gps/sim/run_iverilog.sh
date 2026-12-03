#!/bin/bash
# NEXA-SoC | nexa_uart/gps | batch regression with Icarus Verilog (no GUI)
# Usage: ip/nexa_uart/gps/sim/run_iverilog.sh      (from anywhere)
# Needs: iverilog >= 11 and Python 3 (any of: python3, python, py).
# Exit code 0 = "TB RESULT: PASS". Set NO_PAUSE=1 to skip the final prompt (CI).
# No iverilog? Use run_sim.sh (QuestaSim) instead.

pause_exit() {                       # keep the window open when double-clicked
    if [ -t 0 ] && [ -z "$NO_PAUSE" ]; then read -r -p "Press Enter to close..."; fi
    exit "$1"
}

cd "$(dirname "$0")/../../../.." || pause_exit 1          # -> nexa/ root

# find a Python that really runs (the Windows Store "python3" stub does not)
PY=""
for c in python3 python py; do
    if command -v "$c" >/dev/null 2>&1 && "$c" -c "import sys" >/dev/null 2>&1; then PY="$c"; break; fi
done
if [ -z "$PY" ]; then
    echo "ERROR: no working Python 3 found (tried python3, python, py)."
    echo "       Install Python 3 and tick 'Add to PATH', or use run_sim.sh (QuestaSim)."
    pause_exit 1
fi
if ! command -v iverilog >/dev/null 2>&1 || ! command -v vvp >/dev/null 2>&1; then
    echo "ERROR: iverilog / vvp not found in PATH."
    echo "       Install Icarus Verilog, or use run_sim.sh (QuestaSim) instead."
    pause_exit 1
fi

OUT=${OUT:-${TMPDIR:-/tmp}/nexa_uart_gps_sim}
mkdir -p "$OUT" || pause_exit 1

FILES=$("$PY" scripts/flist.py ip/nexa_uart/gps/nexa_uart_gps.f files)
if [ $? -ne 0 ] || [ -z "$FILES" ]; then
    echo "ERROR: scripts/flist.py failed for ip/nexa_uart/gps/nexa_uart_gps.f"
    pause_exit 1
fi

iverilog -g2012 -Wall -o "$OUT/sim.vvp" -I ip/nexa_common/rtl \
         $FILES ip/nexa_uart/gps/tb/tb_nexa_uart_gps.v 2>&1 | grep -v "timescale"
if [ "${PIPESTATUS[0]}" -ne 0 ]; then echo "ERROR: compile failed"; pause_exit 1; fi

vvp -n "$OUT/sim.vvp" | tee "$OUT/run.log"
if grep -q "TB RESULT: PASS" "$OUT/run.log"; then pause_exit 0; else pause_exit 1; fi
