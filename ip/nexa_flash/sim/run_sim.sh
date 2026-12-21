#!/bin/bash
# NEXA-SoC | run Flash controller simulation (QuestaSim GUI by default, or --iverilog)
set -e
cd "$(dirname "$0")"

if [ "${1:-}" = "--iverilog" ]; then
    iverilog -g2005 -Wall -I../../nexa_common/rtl -o tb_nexa_flash.vvp \
        ../../nexa_bus/nexa_apb/rtl/nexa_apb_regif.v \
        ../../nexa_common/rtl/nexa_sync_fifo.v \
        ../../nexa_common/rtl/nexa_spi_master.v \
        ../rtl/nexa_flash_core.v \
        ../rtl/nexa_apb_flash.v \
        ../rtl/nexa_flash_slot.v \
        ../tb/tb_nexa_flash_model.v \
        ../tb/tb_nexa_flash.v
    vvp tb_nexa_flash.vvp
    rm -f tb_nexa_flash.vvp
else
    vsim -do run_sim.do
fi
