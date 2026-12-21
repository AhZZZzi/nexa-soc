#!/bin/bash
# NEXA-SoC | run I2C simulation (QuestaSim GUI by default, or --iverilog)
set -e
cd "$(dirname "$0")"

if [ "${1:-}" = "--iverilog" ]; then
    iverilog -g2005 -Wall -I../../nexa_common/rtl -o tb_nexa_i2c.vvp \
        ../../nexa_bus/nexa_apb/rtl/nexa_apb_regif.v \
        ../../nexa_common/rtl/nexa_sync_fifo.v \
        ../../nexa_common/rtl/nexa_i2c_master.v \
        ../rtl/nexa_i2c_core.v \
        ../rtl/nexa_apb_i2c.v \
        ../rtl/nexa_i2c_slot.v \
        ../tb/tb_nexa_i2c_slave.v \
        ../tb/tb_nexa_i2c.v
    vvp tb_nexa_i2c.vvp
    rm -f tb_nexa_i2c.vvp
else
    vsim -do run_sim.do
fi
