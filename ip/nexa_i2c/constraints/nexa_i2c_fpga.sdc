# =============================================================================
#  NEXA-SoC | nexa_i2c_fpga.sdc  -  FPGA timing template (Quartus / Vivado)
# =============================================================================
create_clock -name clk -period 20.000 [get_ports clk]
derive_clock_uncertainty

set_false_path -from [get_ports rst_n]
set_false_path -from [get_ports {scl_i sda_i}]
set_false_path -to   [get_ports {scl_oe_o sda_oe_o}]
