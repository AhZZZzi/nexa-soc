#!/bin/bash
#------------------------------------------------------------------------------
#  NEXA-SoC | UAV AI System-on-Chip
#------------------------------------------------------------------------------
#  File        : run_sim.sh
#  Module      : tb_nexa_npu
#  Description : Launches the Questa GUI and runs the NPU test (run_sim.do).
#  Version     : 2.0
#  Notes       : - Replaces the old Icarus Verilog regression script.
#                - Needs 'vsim' on PATH and run_sim.do in the same folder.
#------------------------------------------------------------------------------

cd "$(dirname "$0")" || exit 1

echo "Launching NEXA NPU Simulation..."

vsim -gui -do run_sim.do

echo ""
echo "QuestaSim has exited."
read -r -p "Press Enter to close..."
