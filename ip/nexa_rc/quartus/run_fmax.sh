#!/bin/bash
# NEXA-SoC | run_fmax.sh | block-level Quartus run of nexa_apb_rc (Linux)
# Usage: ./run_fmax.sh [tag] [NAME=VALUE ...]     e.g.  ./run_fmax.sh lean HAS_SW=0 HAS_DIAG=0
cd "$(dirname "$0")" || exit 1
TAG=${1:-base}; shift
quartus_sh -t nexa_rc_fmax.tcl "$@" || { echo "Quartus run FAILED"; exit 1; }
[ -f output_files/nexa_rc_fmax.sta.summary ] || { echo "Reports not found in output_files/"; exit 1; }
mkdir -p results
for e in sta.summary fit.summary sta.rpt fit.rpt; do cp -f output_files/nexa_rc_fmax.$e results/$TAG.$e; done
[ -f output_files/worst_paths.rpt ] && cp -f output_files/worst_paths.rpt results/$TAG.worst_paths.rpt
echo "Done. Results saved in results/$TAG.*"
echo "Flops (design = real, routing = duplicates added by the fitter):"
grep -E 'Total registers|Design implementation registers|Routing optimization registers' results/$TAG.fit.rpt
