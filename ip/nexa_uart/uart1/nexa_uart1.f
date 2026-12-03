// =============================================================================
//  NEXA-SoC | nexa_uart1.f  -  RTL filelist for nexa_uart1_top
//  Usage (run from the nexa/ root):  vlog -work work -f ip/nexa_uart/uart1/nexa_uart1.f
//  The shared UART core (and nexa_cdc_sync / nexa_sync_fifo / nexa_apb_regif)
//  comes from core/nexa_uart_core.f. If you combine several UART filelists,
//  scripts/flist.py removes the duplicates.
// =============================================================================
-f ip/nexa_uart/core/nexa_uart_core.f
ip/nexa_uart/uart1/rtl/nexa_uart1_top.v
