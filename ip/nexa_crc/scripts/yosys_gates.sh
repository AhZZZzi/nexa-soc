#!/bin/bash
# NEXA-SoC | yosys_gates.sh | gate-level cell count with Yosys (no liberty file needed)
# Usage (from anywhere):
#   ip/nexa_crc/scripts/yosys_gates.sh <top> <filelist.f> [NAME=VALUE ...]
# Examples:
#   ip/nexa_crc/scripts/yosys_gates.sh nexa_apb_crc ip/nexa_crc/nexa_crc.f
#   ip/nexa_crc/scripts/yosys_gates.sh nexa_apb_crc ip/nexa_crc/nexa_crc.f UNROLL=8
#   ip/nexa_crc/scripts/yosys_gates.sh nexa_apb_crc ip/nexa_crc/nexa_crc.f UNROLL=1 FIFO_AW=1
# Flattens, maps memories to flops (as an ASIC flow without RAM macros would), then
# technology-maps to a generic AND/OR/XOR/MUX library. The numbers are generic gate
# counts and a ROUGH gate-equivalent estimate (NAND2 = 1), good for comparing options
# against each other; they are not a signed-off area (that needs your real library).
# Needs: yosys, python3. Same conventions as scripts/synth_check.sh.
cd "$(dirname "$0")/../../.." || exit 1          # nexa/ root
TOP=${1:?usage: yosys_gates.sh <top> <filelist.f> [NAME=VALUE ...]}
FL=${2:?usage: yosys_gates.sh <top> <filelist.f> [NAME=VALUE ...]}
shift 2
CHP=""
TAG=""
for a in "$@"; do
    CHP="$CHP -chparam ${a%%=*} ${a#*=}"
    TAG="${TAG}_${a%%=*}${a#*=}"
done
LOG=/tmp/nexa_gates_${TOP}${TAG}.log
STAT=/tmp/nexa_gates_${TOP}${TAG}.stat

FILES=$(python3 scripts/flist.py "$FL" files)   || exit 1
INCS=$(python3 scripts/flist.py "$FL" incdirs | sed 's/^/-I /')

yosys -q -l "$LOG" -p "
    read_verilog -defer $INCS $(echo $FILES);
    hierarchy -check -top $TOP $CHP;
    synth -top $TOP -flatten;
    abc -g AND,NAND,OR,NOR,XOR,XNOR,ANDNOT,ORNOT,MUX;
    opt_clean;
    tee -o $STAT stat
" || { echo "yosys FAILED, see $LOG"; exit 1; }

python3 - "$STAT" "$TOP$TAG" <<'PY'
import re, sys
stat, name = sys.argv[1], sys.argv[2]
cells = {}
for line in open(stat):
    m = re.match(r'\s+(\$_\w+_|\$\w+)\s+(\d+)\s*$', line)
    if m: cells[m.group(1)] = int(m.group(2))
# rough NAND2-equivalent weights (typical standard-cell ratios)
w = {'AND':1.33,'NAND':1.0,'OR':1.33,'NOR':1.0,'XOR':2.33,'XNOR':2.33,'ANDNOT':1.33,'ORNOT':1.33,
     'MUX':2.33,'NOT':0.67,'BUF':0.67}
flops = sum(n for c, n in cells.items() if 'DFF' in c or 'DLATCH' in c)
comb  = sum(n for c, n in cells.items() if not ('DFF' in c or 'DLATCH' in c))
ge_comb = 0.0
for c, n in cells.items():
    m = re.match(r'\$_(\w+?)_$', c)
    if m and m.group(1) in w: ge_comb += n * w[m.group(1)]
ge_ff = flops * 5.5          # D flop with reset ~5-6 GE
print(f"== {name}")
for c in sorted(cells): print(f"   {c:<16} {cells[c]}")
print(f"   ---")
print(f"   flip-flops          : {flops}")
print(f"   combinational cells : {comb}")
print(f"   rough area          : ~{ge_comb:.0f} GE logic + ~{ge_ff:.0f} GE flops = ~{ge_comb+ge_ff:.0f} GE (NAND2 = 1)")
PY
echo "full report: $STAT   log: $LOG"
