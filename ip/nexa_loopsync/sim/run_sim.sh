#!/bin/bash
# NEXA-SoC | run Loop-Sync simulation (QuestaSim GUI by default, or --iverilog)
set -e
cd "$(dirname "$0")"

if [ "${1:-}" = "--iverilog" ]; then
    iverilog -g2005 -Wall -I../../nexa_common/rtl -o tb_nexa_loopsync.vvp \
        ../../nexa_bus/nexa_apb/rtl/nexa_apb_regif.v \
        ../rtl/nexa_loopsync_core.v \
        ../rtl/nexa_apb_loopsync.v \
        ../rtl/nexa_loopsync_slot.v \
        ../tb/tb_nexa_loopsync.v
    vvp tb_nexa_loopsync.vvp
    rm -f tb_nexa_loopsync.vvp
else
    vsim -do run_sim.do
fi
