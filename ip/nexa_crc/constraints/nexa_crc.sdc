# =============================================================================
#  NEXA-SoC | nexa_crc.sdc  -  SDC TEMPLATE (adapt names / numbers to your flow)
#  Scope: block level, top = nexa_apb_crc (or nexa_crc_slot). One clock, no
#  asynchronous inputs, no analog pins. All values are PLACEHOLDERS.
# =============================================================================
set CLK_PERIOD   20.0          ;# ns  (50 MHz system clock)
set CLK_UNCERT    0.30
set IO_FRAC       0.40         ;# fraction of the period given to the outside world

create_clock -name clk -period $CLK_PERIOD [get_ports clk]
set_clock_uncertainty $CLK_UNCERT [get_clocks clk]
set_clock_transition  0.15        [get_clocks clk]

# rst_n is asserted asynchronously, released synchronously by the SoC reset
# synchroniser: only the removal edge is timed by the flow.
set_false_path -from [get_ports rst_n] -to [all_outputs]

# APB side (synchronous to clk)
set apb_in  [get_ports {psel penable pwrite paddr* pwdata* pstrb*}]
set apb_out [get_ports {prdata* pready pslverr}]
set_input_delay  -clock clk [expr {$CLK_PERIOD * $IO_FRAC}] $apb_in
set_output_delay -clock clk [expr {$CLK_PERIOD * $IO_FRAC}] $apb_out

# Notes
# * Every path is single-cycle; the engine consumes UNROLL bits per clock, so the
#   longest path is UNROLL AND/XOR levels (UNROLL = 8 by default). If timing needs
#   it, lower UNROLL (4, 2, 1): area shrinks, throughput drops proportionally.
# * POLY / INIT / XOROUT / CFG are locked while busy, so the paths from those
#   registers through nexa_crc_align into the engine are quasi-static; they can be
#   declared multicycle only if the flow insists (not required: they are single-cycle).
