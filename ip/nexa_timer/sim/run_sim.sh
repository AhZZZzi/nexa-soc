#!/bin/bash
# NEXA-SoC | run timer simulation
cd "$(dirname "$0")"
vsim -do run_sim.do
