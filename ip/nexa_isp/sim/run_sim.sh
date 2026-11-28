#!/bin/bash

cd "$(dirname "$0")" || exit 1

echo "Launching NEXA ISP Simulation..."

# vsim from PATH if available, otherwise the Questa that comes with Quartus
VSIM=vsim
command -v vsim >/dev/null 2>&1 || VSIM=/mnt/c/altera_lite/25.1std/questa_fse/win64/vsim.exe

"$VSIM" -gui -do run_sim.do

echo ""
echo "QuestaSim has exited."
read -r -p "Press Enter to close..."