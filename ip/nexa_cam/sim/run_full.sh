#!/bin/bash
cd "$(dirname "$0")" || exit 1
echo "Launching NEXA Camera IF Full Simulation..."
vsim -gui -do run_full.do
echo ""
echo "QuestaSim has exited."
read -r -p "Press Enter to close..."
