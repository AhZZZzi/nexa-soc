#!/bin/bash
# NEXA-SoC | synth_check.sh | vendor-independent synthesis check with Yosys
# Usage: scripts/synth_check.sh [top_module] [filelist.f]
# Proves the RTL elaborates and synthesises without any FPGA vendor primitive,
# and prints cell / memory-bit counts. It does NOT give timing (that needs a
# liberty file + OpenSTA) and it does not replace the Quartus build.
# Needs: yosys (apt install yosys), python3.
cd "$(dirname "$0")/.." || exit 1
TOP=${1:-nexa_soc_min}
FL=${2:-soc/nexa_soc.f}
LOG=/tmp/nexa_yosys_${TOP}.log

FILES=$(python3 scripts/flist.py "$FL" files)   || exit 1
INCS=$(python3 scripts/flist.py "$FL" incdirs | sed 's/^/-I /')

yosys -q -l "$LOG" -p "
    read_verilog -defer $INCS $(echo $FILES);
    hierarchy -check -top $TOP;
    synth -top $TOP -flatten -run :fine;
    tee -o /tmp/nexa_yosys_${TOP}.stat stat
" || { echo "yosys FAILED, see $LOG"; exit 1; }
echo "== Yosys elaboration + coarse synthesis OK for $TOP"
grep -E "Number of cells|Number of memories|Number of memory bits|\\\$mem|\\\$dff|\\\$mul|\\\$add" /tmp/nexa_yosys_${TOP}.stat | head -20
echo "full report: /tmp/nexa_yosys_${TOP}.stat   log: $LOG"