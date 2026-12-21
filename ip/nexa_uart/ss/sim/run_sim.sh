#!/bin/bash

cd "$(dirname "$0")" || exit 1

echo "Launching NEXA UART sub-system Simulation..."

vsim -gui -do run_sim.do

echo ""
echo "QuestaSim has exited."
read -r -p "Press Enter to close..."
