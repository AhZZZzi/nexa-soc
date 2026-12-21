# ==============================================================================
#  NEXA-SoC | nexa_rc.sdc
#  Portable SDC timing constraints for ASIC synthesis / P&R (OpenLane) & FPGA
#  Scope: nexa_apb_rc (or nexa_rc_slot). Single clock clk, async rc_in_i pin.
# ==============================================================================

if {[info exists ::env(CLOCK_PERIOD)]} {
    set NEXA_CLK_PERIOD $::env(CLOCK_PERIOD)
} elseif {![info exists NEXA_CLK_PERIOD]} {
    set NEXA_CLK_PERIOD 20.0
}

create_clock -name clk -period $NEXA_CLK_PERIOD [get_ports clk]
set_clock_uncertainty -setup 0.25 [get_clocks clk]
set_clock_uncertainty -hold  0.10 [get_clocks clk]

# Async reset and async RC input pin (2-stage CDC sync in nexa_cdc_sync)
set_false_path -from [get_ports rst_n]
set_false_path -from [get_ports rc_in_i]

# Synchronous I/O budget (20% input, 20% output of clock period)
set io_in_dly  [expr {$NEXA_CLK_PERIOD * 0.20}]
set io_out_dly [expr {$NEXA_CLK_PERIOD * 0.20}]

set sync_in [get_ports {psel penable pwrite paddr* pwdata* pstrb* tick_ms_i}]
set_input_delay  -clock clk -max $io_in_dly  $sync_in
set_input_delay  -clock clk -min 0.5         $sync_in
set_output_delay -clock clk -max $io_out_dly [all_outputs]
set_output_delay -clock clk -min 0.0         [all_outputs]
