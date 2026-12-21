# =============================================================================
#  NEXA-SoC | nexa_flash.sdc  -  ASIC / OpenLane SDC TEMPLATE
#  Scope: block level, top = nexa_apb_flash (or nexa_flash_slot). One clock.
#  All values are PLACEHOLDERS to be adapted to the target PDK / SoC budget.
# =============================================================================
set CLK_PERIOD   20.0          ;# ns (50 MHz system clock)
set CLK_UNCERT    0.30
set IO_FRAC       0.40

create_clock -name clk -period $CLK_PERIOD [get_ports clk]
set_clock_uncertainty $CLK_UNCERT [get_clocks clk]
set_clock_transition  0.15        [get_clocks clk]

# rst_n is asserted asynchronously, released synchronously by the SoC reset
# synchroniser; only recovery/removal needs to be timed at chip top.
set_false_path -from [get_ports rst_n] -to [all_outputs]

# APB side (synchronous to clk)
set apb_in  [get_ports {psel penable pwrite paddr* pwdata* pstrb*}]
set apb_out [get_ports {prdata* pready pslverr irq_o}]
set_input_delay  -clock clk [expr {$CLK_PERIOD * $IO_FRAC}] $apb_in
set_output_delay -clock clk [expr {$CLK_PERIOD * $IO_FRAC}] $apb_out

# Registered SPI outputs (glitch-free FFs in nexa_flash_core)
set_output_delay -clock clk [expr {$CLK_PERIOD * $IO_FRAC}] [get_ports {sck_o mosi_o cs_n_o*}]

# Asynchronous MISO input (2-FF synchronised in nexa_spi_master, div_eff >= 2)
set_false_path -from [get_ports {miso_i}]

# Notes
# * SCK is generated synchronously by bit-bang divider registers in
#   nexa_spi_master (f_sck = f_clk / (2 * (max(div,2) + 1))); there are no
#   generated clocks on sck_o.
# * Keep the 2-FF MISO synchroniser pair close during placement:
#     u_core/u_spi/miso_s*.
