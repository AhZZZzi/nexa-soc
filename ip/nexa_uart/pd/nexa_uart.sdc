# =============================================================================
#  NEXA-SoC | nexa_uart.sdc  -  constraint TEMPLATE for the UART blocks
#  Not a sign-off file: copy the lines you need into the SoC SDC and replace the
#  variables. One clock domain, one asynchronous active-low reset (see pd_check.py).
#  Instance paths below follow nexa_uart_ss; change them to your hierarchy.
# =============================================================================
set CLK_PERIOD  20.0      ;# ns, 50 MHz (matches nexa_soc_min CLK_HZ = 50 MHz)
set APB_IN_PCT  0.25      ;# fraction of the period the SoC bus uses before the UART sees the signal
set APB_OUT_PCT 0.25      ;# fraction of the period the SoC bus needs after the UART answers

# ---- clock ------------------------------------------------------------------
# At SoC level reuse the existing clock instead of creating a new one.
create_clock -name clk -period $CLK_PERIOD [get_ports clk]
set_clock_uncertainty -setup 0.25 [get_clocks clk]
set_clock_uncertainty -hold  0.10 [get_clocks clk]

# ---- reset ------------------------------------------------------------------
# rst_n is asynchronous assert / synchronous release: the SoC reset controller
# releases it on clk. STA still checks recovery / removal on every flop, so do
# NOT false-path it. Only buffer the net (reset tree), never gate it.

# ---- APB (synchronous to clk) -------------------------------------------------
set_input_delay  -clock clk -max [expr $CLK_PERIOD * $APB_IN_PCT]  [get_ports {apb_psel_i* apb_penable_i apb_pwrite_i apb_paddr_i* apb_pwdata_i* apb_pstrb_i*}]
set_input_delay  -clock clk -min 0.5                               [get_ports {apb_psel_i* apb_penable_i apb_pwrite_i apb_paddr_i* apb_pwdata_i* apb_pstrb_i*}]
set_output_delay -clock clk -max [expr $CLK_PERIOD * $APB_OUT_PCT] [get_ports {apb_pready_o* apb_pslverr_o* apb_prdata_o*}]
set_output_delay -clock clk -min 0.0                               [get_ports {apb_pready_o* apb_pslverr_o* apb_prdata_o*}]
# irq / dma requests go to the PLIC / DMA, registered inside the UART:
set_output_delay -clock clk -max [expr $CLK_PERIOD * $APB_OUT_PCT] [get_ports {irq_o* dma_rx_req_o* dma_tx_req_o*}]
set_output_delay -clock clk -min 0.0                               [get_ports {irq_o* dma_rx_req_o* dma_tx_req_o*}]

# ---- UART pins: asynchronous to clk -------------------------------------------
# rxd / cts_n enter a 2-flop synchroniser (nexa_cdc_sync). The pin itself has no
# timing relation to clk: cut it, then constrain the path between the two
# synchroniser flops so they are placed next to each other.
set_false_path -from [get_ports {uart0_rxd_i uart1_rxd_i gps_rxd_i uart1_cts_n_i}]
# Pads that leave the chip (registered in the UART): relaxed, the line runs at kbit/s.
set_false_path -to   [get_ports {uart0_txd_o uart1_txd_o gps_txd_o uart1_rts_n_o}]
# If your flow wants a bound instead of a false path:
#   set_max_delay [expr $CLK_PERIOD * 2.0] -to [get_ports {uart0_txd_o uart1_txd_o gps_txd_o uart1_rts_n_o}]

# ---- synchroniser flops --------------------------------------------------------
# Keep them (no retiming, no merging, no logic between them) and place them together.
# Names come from nexa_cdc_sync: register "sh_q". Adapt the patterns to your tool.
#   set_dont_touch [get_cells -hier *u_sync/sh_q_reg*]
#   set_dont_touch [get_cells -hier *g_cts.u_cts/sh_q_reg*]
#   set_max_delay  [expr $CLK_PERIOD * 0.5] -from [get_cells -hier *u_sync/sh_q_reg[0]*] -to [get_cells -hier *u_sync/sh_q_reg[1]*]

# ---- test / scan ---------------------------------------------------------------
# No derived or gated clock exists inside the UART: scan chains can use clk directly.
# Flops without reset are only the two FIFO storage arrays (304 flops in the default
# core): give them scan like any other flop; their content is never observed before
# it is written (read data is masked while the FIFO is empty).
