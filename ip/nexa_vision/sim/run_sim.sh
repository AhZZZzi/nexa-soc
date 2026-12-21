#!/usr/bin/env bash
cd "$(dirname "$0")" || exit 1

if [ "${1:-}" = "--iverilog" ]; then
    ROOT="$(cd ../../.. && pwd)"
    cd "$ROOT" || exit 1
    mkdir -p ip/nexa_vision/sim/build
    iverilog -g2005 -Wall -Iip/nexa_common/rtl \
      -o ip/nexa_vision/sim/build/tb_nexa_vision.vvp \
      ip/nexa_bus/nexa_axi/rtl/nexa_axi_regif.v \
      ip/nexa_common/rtl/nexa_ram_sdp.v \
      ip/nexa_common/rtl/nexa_seq_mul.v \
      ip/nexa_common/rtl/nexa_seq_div.v \
      -f ip/nexa_vision/nexa_vision.f \
      ip/nexa_vision/tb/tb_nexa_vision.v
    vvp ip/nexa_vision/sim/build/tb_nexa_vision.vvp
    exit $?
fi

echo "Launching NEXA Vision Acc Simulation..."

VSIM=""
if command -v vsim >/dev/null 2>&1; then
    VSIM="vsim"
elif command -v vsim.exe >/dev/null 2>&1; then
    VSIM="vsim.exe"
elif [ -x "/c/altera_lite/25.1std/questa_fse/win64/vsim.exe" ]; then
    VSIM="/c/altera_lite/25.1std/questa_fse/win64/vsim.exe"
elif [ -x "/mnt/c/altera_lite/25.1std/questa_fse/win64/vsim.exe" ]; then
    VSIM="/mnt/c/altera_lite/25.1std/questa_fse/win64/vsim.exe"
fi

if [ -z "$VSIM" ]; then
    echo "ERROR: QuestaSim (vsim) not found in PATH or default Quartus path."
    read -r -p "Press Enter to close..."
    exit 1
fi

if [ "${1:-}" = "--batch" ]; then
    "$VSIM" -c -do "do run_sim.do; quit -f"
    exit $?
fi

"$VSIM" -gui -do run_sim.do

echo ""
echo "QuestaSim has exited."
read -r -p "Press Enter to close..."
