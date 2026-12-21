# ==============================================================================
#  NEXA-SoC | nexa_cam.sdc
#  Portable dual-clock SDC timing constraints for OpenSTA / OpenLane 2
# ==============================================================================

if {![info exists NEXA_CLK_PERIOD]} {
    set NEXA_CLK_PERIOD 20.0
}
if {![info exists NEXA_PCLK_PERIOD]} {
    set NEXA_PCLK_PERIOD 20.0
}

create_clock -name clk      -period $NEXA_CLK_PERIOD  [get_ports clk]
create_clock -name cam_pclk -period $NEXA_PCLK_PERIOD [get_ports cam_pclk_i]

set_clock_uncertainty 0.25 [get_clocks clk]
set_clock_uncertainty 0.25 [get_clocks cam_pclk]

# Async CDC between system clock and camera pixel clock (nexa_async_fifo & nexa_cdc_sync)
set_clock_groups -asynchronous -group [get_clocks clk] -group [get_clocks cam_pclk]

# Async-assert active-low reset
set_false_path -from [get_ports rst_n]

# System-clock domain I/O (AXI4 slave + AXI-Stream)
set io_in_dly  [expr {$NEXA_CLK_PERIOD * 0.20}]
set io_out_dly [expr {$NEXA_CLK_PERIOD * 0.20}]
set sys_inputs [get_ports {s_awid* s_awaddr* s_awvalid s_wdata* s_wstrb* s_wvalid s_bready s_arid* s_araddr* s_arvalid s_rready str_tready_i}]

set_input_delay  -clock clk -max $io_in_dly  $sys_inputs
set_input_delay  -clock clk -min 0.5         $sys_inputs
set_output_delay -clock clk -max $io_out_dly [all_outputs]
set_output_delay -clock clk -min 0.0         [all_outputs]

# Camera DVP inputs (synchronous to cam_pclk_i)
set cam_in_dly [expr {$NEXA_PCLK_PERIOD * 0.25}]
set_input_delay  -clock cam_pclk -max $cam_in_dly [get_ports {cam_vsync_i cam_href_i cam_data_i*}]
set_input_delay  -clock cam_pclk -min 0.5         [get_ports {cam_vsync_i cam_href_i cam_data_i*}]
