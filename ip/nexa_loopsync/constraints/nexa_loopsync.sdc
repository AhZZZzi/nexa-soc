# =============================================================================
#  NEXA-SoC | nexa_loopsync.sdc  -  ASIC / OpenLane SDC TEMPLATE
#  Scope: block level, top = nexa_apb_loopsync (or nexa_loopsync_slot). One clock.
# =============================================================================
set CLK_PERIOD   20.0          ;# ns (50 MHz system clock)
set CLK_UNCERT    0.30
set IO_FRAC       0.40

create_clock -name clk -period $CLK_PERIOD [get_ports clk]
set_clock_uncertainty $CLK_UNCERT [get_clocks clk]
set_clock_transition  0.15        [get_clocks clk]

set_false_path -from [get_ports rst_n] -to [all_outputs]

# APB side (synchronous to clk)
set apb_in  [get_ports {psel penable pwrite paddr* pwdata* pstrb* done_i}]
set apb_out [get_ports {prdata* pready pslverr loop_trig_o sub_trig_o irq_o}]
set_input_delay  -clock clk [expr {$CLK_PERIOD * $IO_FRAC}] $apb_in
set_output_delay -clock clk [expr {$CLK_PERIOD * $IO_FRAC}] $apb_out

# Asynchronous external DRDY inputs (2-FF synchronised in nexa_loopsync_core)
set_false_path -from [get_ports {drdy_i*}]

# Notes
# * Keep the 2-FF DRDY synchroniser pairs close together during placement:
#     u_core/sync0_q*, u_core/sync1_q*.
