# =============================================================================
#  NEXA-SoC | nexa_flash_fpga.sdc  -  FPGA timing template (Quartus / Vivado)
# =============================================================================
create_clock -name clk -period 20.000 [get_ports clk]
derive_clock_uncertainty

set_false_path -from [get_ports rst_n]
set_false_path -from [get_ports {miso_i}]
set_false_path -to   [get_ports {sck_o mosi_o cs_n_o*}]
