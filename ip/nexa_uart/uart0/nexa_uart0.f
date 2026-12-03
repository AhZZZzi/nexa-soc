// =============================================================================
//  NEXA-SoC | nexa_uart0.f  -  RTL filelist for nexa_uart0_top
//  Usage (run from the nexa/ root):  vlog -work work -f ip/nexa_uart/uart0/nexa_uart0.f
//  The shared UART core (and nexa_cdc_sync / nexa_sync_fifo / nexa_apb_regif)
//  comes from core/nexa_uart_core.f. If you combine several UART filelists,
//  scripts/flist.py removes the duplicates.
// =============================================================================
-f ip/nexa_uart/core/nexa_uart_core.f
ip/nexa_uart/uart0/rtl/nexa_uart0_top.v
