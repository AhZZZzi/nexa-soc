#!/usr/bin/env bash
cd "$(dirname "$0")" || exit 1

if [ "${1:-}" = "--iverilog" ]; then
    ROOT="$(cd ../../.. && pwd)"
    cd "$ROOT" || exit 1
    mkdir -p ip/nexa_sdram/sim/build
    iverilog -g2005 -Wall \
      -o ip/nexa_sdram/sim/build/tb_nexa_sdram.vvp \
      -f ip/nexa_sdram/nexa_sdram.f \
      ip/nexa_sdram/tb/nexa_sdram_model.v \
      ip/nexa_sdram/tb/tb_nexa_sdram.v || exit 1
    vvp -n ip/nexa_sdram/sim/build/tb_nexa_sdram.vvp
    exit $?
fi

echo "Launching NEXA External SDRAM Simulation..."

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
