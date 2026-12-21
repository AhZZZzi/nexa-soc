# ==============================================================================
#  NEXA-SoC | nexa_sdram.sdc
#  Portable SDC timing constraints for ASIC synthesis / P&R (OpenLane) & FPGA
# ==============================================================================

if {![info exists NEXA_CLK_PERIOD]} {
    set NEXA_CLK_PERIOD 20.0
}

create_clock -name clk -period $NEXA_CLK_PERIOD [get_ports clk]
set_clock_uncertainty -setup 0.25 [get_clocks clk]
set_clock_uncertainty -hold  0.10 [get_clocks clk]

set_false_path -from [get_ports rst_n]

set io_in_dly  [expr {$NEXA_CLK_PERIOD * 0.25}]
set io_out_dly [expr {$NEXA_CLK_PERIOD * 0.25}]

set sync_in [get_ports {s_awid* s_awaddr* s_awlen* s_awsize* s_awvalid s_wdata* s_wstrb* s_wlast s_wvalid s_bready s_arid* s_araddr* s_arlen* s_arsize* s_arvalid s_rready sdram_dq_i*}]
set_input_delay  -clock clk -max $io_in_dly  $sync_in
set_input_delay  -clock clk -min 0.5         $sync_in
set_output_delay -clock clk -max $io_out_dly [all_outputs]
set_output_delay -clock clk -min 0.0         [all_outputs]
