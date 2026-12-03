# =============================================================================
#  NEXA-SoC | nexa_apb_adc  -  SDC TEMPLATE (adapt names / numbers to your flow)
#  Scope: block level, top = nexa_apb_adc (or nexa_adc_slot). One clock.
#  All values below are PLACEHOLDERS to be replaced by the SoC budget.
# =============================================================================

# ---- clock -------------------------------------------------------------------
set CLK_PERIOD   20.0          ;# ns  (50 MHz system clock)
set CLK_UNCERT    0.30
set IO_FRAC       0.40         ;# fraction of the period given to the outside world
set MACRO_SETUP   3.0          ;# ns the analog macro needs on dac/smp/ch before the next edge
set MACRO_HOLD    0.2

create_clock -name clk -period $CLK_PERIOD [get_ports clk]
set_clock_uncertainty $CLK_UNCERT [get_clocks clk]
set_clock_transition  0.15        [get_clocks clk]

# ---- reset -------------------------------------------------------------------
# rst_n is asserted asynchronously, released synchronously by the SoC reset
# synchroniser: only the removal edge is timed by the flow, so no false path is
# needed for reset recovery; remove the next line if your flow checks it.
set_false_path -from [get_ports rst_n] -to [all_outputs]

# ---- APB side (synchronous to clk) ------------------------------------------------
set apb_in  [get_ports {psel penable pwrite paddr* pwdata* pstrb*}]
set apb_out [get_ports {prdata* pready pslverr irq_o stream_vld_o stream_ch_o* stream_data_o*}]
set_input_delay  -clock clk [expr {$CLK_PERIOD * $IO_FRAC}] $apb_in
set_output_delay -clock clk [expr {$CLK_PERIOD * $IO_FRAC}] $apb_out

# ---- analog macro boundary ----------------------------------------------------
# dac / smp / ch come straight from flops; the macro needs them stable
# MACRO_SETUP before the capture edge of its own logic.
set_output_delay -clock clk -max $MACRO_SETUP [get_ports {adc_dac_o* adc_smp_o adc_ch_o* adc_pd_o}]
set_output_delay -clock clk -min -$MACRO_HOLD [get_ports {adc_dac_o* adc_smp_o adc_ch_o* adc_pd_o}]

# ---- asynchronous inputs: timed only up to the first synchroniser flop --------------
# adc_cmp_i  : comparator result (CMP_SYNC = 1: 2-FF sync inside nexa_adc_sar)
# ext_trig_i : external triggers (2-FF sync per input)
set_false_path -from [get_ports {adc_cmp_i ext_trig_i*}]

# ---- synchronisers: keep them intact and close together ----------------------------
# (instance names: u_sar/g_sync.u_sync and g_trg[*].u_sync, cell u_sync = nexa_cdc_sync)
# set_dont_touch [get_cells -hier *u_sync*]
# For placement: group the two flops of every synchroniser (same row, abutted).

# ---- notes ------------------------------------------------------------------------
# * The ADC engine only advances on a clock ENABLE (nexa_adc_tick): there is no
#   derived clock and no multicycle path; every path is single-cycle.
# * With CMP_SYNC = 1 the register DIV must be >= 2 (tick period >= 3 clk).
# * Test mode (TESTCFG.TEST_EN): the comparator is replaced by a RES-bit magnitude
#   compare (TESTCODE >= DAC) feeding the synchroniser, still a single-cycle path.
