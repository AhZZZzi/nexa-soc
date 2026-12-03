#!/bin/bash
# NEXA-SoC | ADC integration check (ADC slot behind the real nexa_apb_mux)
cd "$(dirname "$0")"
vsim -do run_sim_soc.do
