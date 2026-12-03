#!/bin/bash
# NEXA-SoC | run failsafe simulation in QuestaSim (GUI + waveform)
#   ./run_sim.sh        unit testbench  (tb_nexa_failsafe)
#   ./run_sim.sh bus    bus testbench   (tb_nexa_failsafe_bus: real apb mux + timer)
cd "$(dirname "$0")" || exit 1
if [ "$1" == "bus" ]; then
    vsim -do run_sim_bus.do
else
    vsim -do run_sim.do
fi
