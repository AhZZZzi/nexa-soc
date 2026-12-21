# ==============================================================================
#  NEXA-SoC | nexa_plic.sdc
#  Portable SDC timing constraints template for ASIC synthesis / P&R and FPGA
#  (Synopsys DC / ICC2 / Cadence Genus / Innovus / OpenROAD / Quartus / Vivado)
# ==============================================================================

# Default target clock period (ns): 20.0 ns = 50 MHz (matches SoC CLK_HZ)
if {![info exists NEXA_CLK_PERIOD]} {
    set NEXA_CLK_PERIOD 20.0
}

create_clock -name clk -period $NEXA_CLK_PERIOD [get_ports clk]
set_clock_uncertainty -setup 0.25 [get_clocks clk]
set_clock_uncertainty -hold  0.10 [get_clocks clk]

# Synchronous reset path: rst_n is async-assert, sync-released outside
set_false_path -from [get_ports rst_n]

# Block-level I/O timing budget (20% input, 20% output of clock period)
set io_in_dly  [expr {$NEXA_CLK_PERIOD * 0.20}]
set io_out_dly [expr {$NEXA_CLK_PERIOD * 0.20}]

set apb_inputs [get_ports {psel penable pwrite paddr[*] pwdata[*] pstrb[*]}]
set_input_delay  -clock clk -max $io_in_dly  $apb_inputs
set_input_delay  -clock clk -min 0.5         $apb_inputs
set_output_delay -clock clk -max $io_out_dly [all_outputs]
set_output_delay -clock clk -min 0.0         [all_outputs]

# Asynchronous external interrupt inputs enter 2+-stage CDC synchronisers
# (nexa_cdc_sync inside nexa_plic_gateway when SYNC_STAGES >= 2).
# Comment out if SYNC_STAGES == 0 (purely synchronous internal SoC wiring).
if {[llength [get_cells -quiet -hierarchical *u_sync*]] > 0} {
    set_false_path -from [get_ports irq_src_i[*]]
} else {
    set_input_delay -clock clk -max $io_in_dly [get_ports irq_src_i[*]]
    set_input_delay -clock clk -min 0.5        [get_ports irq_src_i[*]]
}
