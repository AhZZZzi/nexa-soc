# ==============================================================================
#  NEXA-SoC | nexa_failsafe.sdc
#  NOT for OpenLane: OpenLane builds its own SDC from CLOCK_PORT / CLOCK_PERIOD.
#  Portable SDC timing constraints template for ASIC synthesis / P&R and FPGA
#  (Synopsys DC / ICC2 / Cadence Genus / Innovus / OpenROAD / Quartus / Vivado)
# ==============================================================================

# Default target clock period (ns): 10.0 ns = 100 MHz (adjust per technology)
if {![info exists NEXA_CLK_PERIOD]} {
    set NEXA_CLK_PERIOD 10.0
}

create_clock -name clk -period $NEXA_CLK_PERIOD [get_ports clk]
set_clock_uncertainty [expr {$NEXA_CLK_PERIOD * 0.05}] [get_clocks clk]

# rst_n / por_n: async assert, released synchronously outside this block
set_false_path -from [get_ports {rst_n por_n}]

# Block-level I/O timing budget (20% input, 20% output of clock period)
set io_in_dly  [expr {$NEXA_CLK_PERIOD * 0.20}]
set io_out_dly [expr {$NEXA_CLK_PERIOD * 0.20}]

set ctrl_ports [get_ports {clk rst_n por_n}]
set_input_delay  -clock clk -max $io_in_dly  [remove_from_collection [all_inputs] $ctrl_ports]
set_input_delay  -clock clk -min 0.0         [remove_from_collection [all_inputs] $ctrl_ports]
set_output_delay -clock clk -max $io_out_dly [all_outputs]
set_output_delay -clock clk -min 0.0         [all_outputs]

# ------------------------------------------------------------------------------
# Only when the level inputs are really asynchronous (parameter IN_SYNC >= 2):
# the input vector goes through nexa_cdc_sync. Replace the input delay above for
# flt_i / prearm_i / rc_arm_i / thr_low_i / wdt_halt_i / wdt_kick_i by:
#
#   set_false_path -from [get_ports {flt_i* prearm_i* rc_arm_i thr_low_i \
#                                    wdt_halt_i wdt_kick_i}] \
#                  -to   [get_pins -hier *u_sync/sh_q_reg*/D]
#
# (cell / pin name depends on the tool; the ASIC flow should instead swap the
#  body of nexa_cdc_sync for the library synchroniser cell, ports unchanged.)
# ------------------------------------------------------------------------------
