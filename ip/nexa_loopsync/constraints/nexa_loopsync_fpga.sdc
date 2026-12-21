# =============================================================================
#  NEXA-SoC | nexa_loopsync_fpga.sdc  -  FPGA timing template (Quartus / Vivado)
# =============================================================================
create_clock -name clk -period 20.000 [get_ports clk]
derive_clock_uncertainty

set_false_path -from [get_ports rst_n]
set_false_path -from [get_ports {drdy_i*}]
