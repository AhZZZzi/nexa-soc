# ==============================================================================
#  NEXA-SoC | nexa_fusion.sdc
#  Portable SDC timing constraints for ASIC synthesis / P&R (OpenLane) & FPGA
# ==============================================================================

if {![info exists NEXA_CLK_PERIOD]} {
    set NEXA_CLK_PERIOD 20.0
}

create_clock -name clk -period $NEXA_CLK_PERIOD [get_ports clk]
set_clock_uncertainty -setup 0.25 [get_clocks clk]
set_clock_uncertainty -hold  0.10 [get_clocks clk]

set_false_path -from [get_ports rst_n]

set io_in_dly  [expr {$NEXA_CLK_PERIOD * 0.20}]
set io_out_dly [expr {$NEXA_CLK_PERIOD * 0.20}]

set sync_in [get_ports {psel penable pwrite paddr* pwdata* pstrb* gyro_valid_i gyro_data_i* acc_valid_i acc_data_i* flow_valid_i flow_data_i* alt_valid_i alt_i*}]
set_input_delay  -clock clk -max $io_in_dly  $sync_in
set_input_delay  -clock clk -min 0.5         $sync_in
set_output_delay -clock clk -max $io_out_dly [all_outputs]
set_output_delay -clock clk -min 0.0         [all_outputs]
