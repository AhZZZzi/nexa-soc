#!/bin/bash
# NEXA-SoC | run PLIC simulation
cd "$(dirname "$0")"
vsim -do run_sim.do
