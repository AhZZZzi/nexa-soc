#!/bin/bash
#------------------------------------------------------------------------------
#  NEXA-SoC | UAV AI System-on-Chip
#------------------------------------------------------------------------------
#  File        : run_ref.sh
#  Module      : tb_nexa_npu_ref
#  Description : Launches the Questa GUI and runs the RTL vs model test (run_ref.do).
#  Version     : 1.0
#  Notes       : - Run nexa_ai_model/npu/gen_vectors.py first.
#                - Needs 'vsim' on PATH and run_ref.do in the same folder.
#------------------------------------------------------------------------------

cd "$(dirname "$0")" || exit 1

echo "Launching NEXA NPU Reference Check..."

vsim -gui -do run_ref.do

echo ""
echo "QuestaSim has exited."
read -r -p "Press Enter to close..."
