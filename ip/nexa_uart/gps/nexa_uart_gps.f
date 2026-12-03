// =============================================================================
//  NEXA-SoC | nexa_uart_gps.f  -  RTL filelist for nexa_uart_gps_top
//  Usage (run from the nexa/ root):  vlog -work work -f ip/nexa_uart/gps/nexa_uart_gps.f
//  The shared UART core (and nexa_cdc_sync / nexa_sync_fifo / nexa_apb_regif)
//  comes from core/nexa_uart_core.f. If you combine several UART filelists,
//  scripts/flist.py removes the duplicates.
// =============================================================================
-f ip/nexa_uart/core/nexa_uart_core.f
ip/nexa_uart/gps/rtl/nexa_uart_gps_top.v
