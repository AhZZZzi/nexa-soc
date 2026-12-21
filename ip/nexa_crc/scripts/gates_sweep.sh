#!/bin/bash
# NEXA-SoC | gates_sweep.sh | gate-level area vs UNROLL / FIFO_AW for the CRC block
# Usage (Windows cmd or any shell, from the nexa/ root):
#   bash ip/nexa_crc/scripts/gates_sweep.sh
# Runs yosys_gates.sh for a few configurations and prints one comparison table.
cd "$(dirname "$0")/../../.." || exit 1
Y=ip/nexa_crc/scripts/yosys_gates.sh
F=ip/nexa_crc/nexa_crc.f
CONFIGS=("UNROLL=1 FIFO_AW=1" "UNROLL=2 FIFO_AW=1" "UNROLL=4 FIFO_AW=1" "UNROLL=8 FIFO_AW=1" "UNROLL=4 FIFO_AW=2")
printf "%-24s %10s %12s %s\n" "configuration" "flip-flops" "comb. cells" "rough area (NAND2 = 1)"
printf "%-24s %10s %12s %s\n" "------------------------" "----------" "------------" "----------------------"
for c in "${CONFIGS[@]}"; do
    # shellcheck disable=SC2086
    out=$(bash "$Y" nexa_apb_crc "$F" $c 2>&1) || { echo "FAILED for: $c"; echo "$out" | tail -5; continue; }
    ff=$(echo "$out"   | grep "flip-flops"          | sed 's/.*: *//')
    cb=$(echo "$out"   | grep "combinational cells" | sed 's/.*: *//')
    ar=$(echo "$out"   | grep "rough area"          | sed 's/.*= *~//; s/ GE.*//')
    printf "%-24s %10s %12s %s GE\n" "$c" "$ff" "$cb" "$ar"
done
echo
echo "Default build is UNROLL=4 FIFO_AW=1. Rough GE = typical standard-cell ratios; for"
echo "comparing options only. Per-run details: /tmp/nexa_gates_nexa_apb_crc*.stat"
