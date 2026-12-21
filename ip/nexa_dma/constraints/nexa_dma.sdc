# ==============================================================================
#  NEXA-SoC | nexa_dma.sdc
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

set sync_inputs [get_ports {c_awid* c_awaddr* c_awvalid c_wdata* c_wstrb* c_wvalid c_bready c_arid* c_araddr* c_arvalid c_rready m_awready m_wready m_bid* m_bresp* m_bvalid m_arready m_rid* m_rdata* m_rresp* m_rlast m_rvalid str_tdata_i* str_tvalid_i str_tlast_i}]
set_input_delay  -clock clk -max $io_in_dly  $sync_inputs
set_input_delay  -clock clk -min 0.5         $sync_inputs
set_output_delay -clock clk -max $io_out_dly [all_outputs]
set_output_delay -clock clk -min 0.0         [all_outputs]
