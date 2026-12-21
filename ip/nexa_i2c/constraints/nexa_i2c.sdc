# =============================================================================
#  NEXA-SoC | nexa_i2c.sdc  -  ASIC / OpenLane SDC TEMPLATE
#  Scope: block level, top = nexa_apb_i2c (or nexa_i2c_slot). One clock.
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

# Open-drain I2C outputs (registered in nexa_i2c_master, glitch-free)
set_output_delay -clock clk [expr {$CLK_PERIOD * $IO_FRAC}] [get_ports {scl_oe_o sda_oe_o}]

# Asynchronous open-drain line inputs (2-FF synchronised in nexa_i2c_master & core)
set_false_path -from [get_ports {scl_i sda_i}]

# Notes
# * All I2C timing is generated synchronously via quarter-bit clock enables
#   (nexa_i2c_master, div_eff >= 3); there are no derived clocks.
# * Keep the 2-FF synchroniser pairs close together during placement:
#     u_core/u_master/scl_s*, u_core/u_master/sda_s*, u_core/scl_mon_q*, u_core/sda_mon_q*.
