# =============================================================================
#  NEXA-SoC | nexa_rc_fpga.sdc  -  TimeQuest constraints for a BLOCK-LEVEL Quartus run
#  Same clock as the SoC (CLOCK_50, 20 ns). The ports are virtual pins in this
#  run, so only the internal register-to-register paths are timed.
#  For the ASIC flow use constraints/nexa_rc.sdc instead.
# =============================================================================
create_clock -name clk -period 20.000 [get_ports clk]

derive_clock_uncertainty

# reset: timed only up to the first flop
set_false_path -from [get_ports rst_n]

# asynchronous RC pin: goes into the 2-flop synchroniser
set_false_path -from [get_ports rc_in_i]
