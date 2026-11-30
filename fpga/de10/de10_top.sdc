# NEXA-SoC | de10_top.sdc
create_clock -name CLOCK_50 -period 20.000 [get_ports CLOCK_50]

# 25 MHz pixel clock of the camera 0 stand-in: divide-by-2 register clock
create_generated_clock -name pclk0_gen -source [get_ports CLOCK_50] -divide_by 2 [get_registers {pclk0_q}]

# 12.5 MHz pixel clock of the camera 1 stand-in: divide-by-4 (bit 1 of a 2-bit counter)
create_generated_clock -name pclk1_gen -source [get_ports CLOCK_50] -divide_by 4 [get_registers {pdiv1_q[1]}]

derive_clock_uncertainty

# clk and the pixel clocks are asynchronous: the crossings use Gray-code pointers,
# toggles and 2-FF synchronisers (nexa_cdc_sync, nexa_async_fifo)
set_clock_groups -asynchronous -group {CLOCK_50} -group {pclk0_gen} -group {pclk1_gen}

set_false_path -from [get_ports {KEY[*] SW[*]}]
set_false_path -to   [get_ports {LEDR[*] HEX0[*] HEX1[*] HEX2[*] HEX3[*] HEX4[*] HEX5[*]}]