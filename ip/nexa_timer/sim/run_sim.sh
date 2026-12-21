#!/usr/bin/env bash
# NEXA-SoC | run timer simulation
cd "$(dirname "$0")" || exit 1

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
    echo "ERROR: QuestaSim (vsim) not found."
    read -r -p "Press Enter to close..."
    exit 1
fi

"$VSIM" -gui -do run_sim.do

echo ""
echo "QuestaSim has exited."
read -r -p "Press Enter to close..."
