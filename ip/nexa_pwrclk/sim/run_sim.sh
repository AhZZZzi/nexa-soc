#!/bin/bash
# NEXA-SoC | run PWRCLK simulation (QuestaSim GUI by default, or --iverilog)
set -e
cd "$(dirname "$0")"

if [ "${1:-}" = "--iverilog" ]; then
    iverilog -g2005 -Wall -I../../nexa_common/rtl -o tb_nexa_pwrclk.vvp \
        ../../nexa_bus/nexa_apb/rtl/nexa_apb_regif.v \
        ../../nexa_common/rtl/nexa_cdc_sync.v \
        ../rtl/nexa_icg.v \
        ../rtl/nexa_clk_mux2.v \
        ../rtl/nexa_pwr_seq.v \
        ../rtl/nexa_apb_pwrclk.v \
        ../rtl/nexa_pwrclk_slot.v \
        ../tb/tb_nexa_pwrclk.v
    vvp tb_nexa_pwrclk.vvp
    rm -f tb_nexa_pwrclk.vvp
else
    vsim -do run_sim.do
fi
