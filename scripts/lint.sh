#!/bin/bash
# NEXA-SoC | lint.sh | Verilator lint of a filelist (default: the whole SoC)
# Usage: scripts/lint.sh [top_module] [filelist.f]
#   scripts/lint.sh                                 -> nexa_soc_min, soc/nexa_soc.f
#   scripts/lint.sh nexa_dma ip/nexa_dma/nexa_dma.f -> one IP only
# Needs: verilator (apt install verilator). Never fails the build: it prints
# a count per warning type so you can fix them type by type.
cd "$(dirname "$0")/.." || exit 1
TOP=${1:-nexa_soc_min}
FL=${2:-soc/nexa_soc.f}
LOG=/tmp/nexa_lint_${TOP}.log

verilator --lint-only -Wall -Wno-fatal -Wno-DECLFILENAME -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY \
          --top-module "$TOP" -f "$FL" > "$LOG" 2>&1
RC=$?

# third-party code (PicoRV32) is not ours: hide it from the summary
grep -v "third_party" "$LOG" > "$LOG.ours"
echo "== errors"; grep -c "^%Error" "$LOG.ours"
echo "== warnings by type (our code only)"
grep -oE "^%Warning-[A-Z0-9_]+" "$LOG.ours" | sort | uniq -c | sort -rn
echo "full log: $LOG   (ours only: $LOG.ours)"
exit $RC