# ==============================================================================
#  NEXA-SoC | nexa_bus.sdc
#  Portable SDC timing constraints for OpenSTA / OpenLane 2, ASIC & FPGA
# ==============================================================================

if {![info exists NEXA_CLK_PERIOD]} {
    set NEXA_CLK_PERIOD 20.0
}

create_clock -name clk -period $NEXA_CLK_PERIOD [get_ports clk]
set_clock_uncertainty -setup 0.25 [get_clocks clk]
set_clock_uncertainty -hold  0.10 [get_clocks clk]

# Async-assert, sync-released active-low reset
set_false_path -from [get_ports rst_n]

# Block-level I/O timing budget (20% input, 20% output)
set io_in_dly  [expr {$NEXA_CLK_PERIOD * 0.20}]
set io_out_dly [expr {$NEXA_CLK_PERIOD * 0.20}]

set sync_inputs [get_ports {s_awid* s_awaddr* s_awlen* s_awsize* s_awburst* s_awvalid* s_wdata* s_wstrb* s_wlast* s_wvalid* s_bready* s_arid* s_araddr* s_arlen* s_arsize* s_arburst* s_arvalid* s_rready* ext_awready* ext_wready* ext_bid* ext_bresp* ext_bvalid* ext_arready* ext_rid* ext_rdata* ext_rresp* ext_rlast* ext_rvalid* apb_pready_i* apb_pslverr_i* apb_prdata_i* boot_mode_i*}]
set_input_delay  -clock clk -max $io_in_dly  $sync_inputs
set_input_delay  -clock clk -min 0.5         $sync_inputs
set_output_delay -clock clk -max $io_out_dly [all_outputs]
set_output_delay -clock clk -min 0.0         [all_outputs]
