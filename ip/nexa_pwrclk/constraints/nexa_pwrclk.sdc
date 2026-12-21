# =============================================================================
#  NEXA-SoC | nexa_pwrclk.sdc  -  ASIC / OpenLane SDC TEMPLATE
#  Scope: block level, top = nexa_apb_pwrclk (or nexa_pwrclk_slot).
#  All values are PLACEHOLDERS to be adapted to the target PDK / SoC budget.
# =============================================================================
set CLK_PERIOD   20.0          ;# ns (50 MHz reference clock)
set PLL_PERIOD   10.0          ;# ns (100 MHz PLL clock when HAS_CLK_MUX=1)
set CLK_UNCERT    0.30
set IO_FRAC       0.40

create_clock -name clk     -period $CLK_PERIOD [get_ports clk]
# Uncomment when HAS_CLK_MUX=1 and pll_clk_i is driven by a real PLL macro:
# create_clock -name pll_clk -period $PLL_PERIOD [get_ports pll_clk_i]
# set_clock_groups -asynchronous -group [get_clocks clk] -group [get_clocks pll_clk]

set_clock_uncertainty $CLK_UNCERT [get_clocks clk]
set_clock_transition  0.15        [get_clocks clk]

set_false_path -from [get_ports rst_n] -to [all_outputs]

# Asynchronous status/request inputs (2-FF synced inside nexa_apb_pwrclk / nexa_pwr_seq)
set_false_path -from [get_ports {pll_lock_i wake_evt_i pwr_ack_i*}]

# APB side (synchronous to clk)
set apb_in  [get_ports {psel penable pwrite paddr* pwdata* pstrb*}]
set apb_out [get_ports {prdata* pready pslverr irq_o}]
set_input_delay  -clock clk [expr {$CLK_PERIOD * $IO_FRAC}] $apb_in
set_output_delay -clock clk [expr {$CLK_PERIOD * $IO_FRAC}] $apb_out

# Notes
# * When HAS_ICG=1, replace nexa_icg.v with the target PDK standard ICG cell
#   (e.g. sky130_fd_sc_hd__dlclkp / gf180mcu_fd_sc_mcu7t5v0__icgtp) for clean
#   CTS clock-gating checks and DFT scan_en_q bypass.
# * When HAS_CLK_MUX=1, declare generated clocks at u_clk_mux/clk_o if needed.
