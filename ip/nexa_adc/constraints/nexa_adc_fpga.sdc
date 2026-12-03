# =============================================================================
#  NEXA-SoC | nexa_adc_fpga.sdc  -  TimeQuest constraints for a BLOCK-LEVEL Quartus run
#  Same clock as the SoC (CLOCK_50, 20 ns). The ports are virtual pins in this
#  run, so only the internal register-to-register paths are timed.
#  For the ASIC flow use constraints/nexa_adc.sdc instead.
# =============================================================================
create_clock -name clk -period 20.000 [get_ports clk]

derive_clock_uncertainty

# asynchronous inputs: timed only up to the first synchroniser flop
set_false_path -from [get_ports {rst_n adc_cmp_i ext_trig_i[*]}]
