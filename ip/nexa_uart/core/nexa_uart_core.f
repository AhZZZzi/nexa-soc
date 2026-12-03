// =============================================================================
//  NEXA-SoC | nexa_uart_core.f  -  RTL filelist of the shared UART core
//  Usage (run from the nexa/ root):  vlog -work work -f ip/nexa_uart/core/nexa_uart_core.f
//  Note: nexa_cdc_sync.v / nexa_sync_fifo.v (nexa_common) and nexa_apb_regif.v
//  (nexa_bus/apb) are shared with other filelists: do not list them twice when
//  combined (scripts/flist.py removes duplicates).
// =============================================================================
+incdir+ip/nexa_common/rtl
ip/nexa_common/rtl/nexa_cdc_sync.v
ip/nexa_common/rtl/nexa_sync_fifo.v
ip/nexa_bus/nexa_apb/rtl/nexa_apb_regif.v
ip/nexa_uart/core/rtl/nexa_uart_baud.v
ip/nexa_uart/core/rtl/nexa_uart_tx.v
ip/nexa_uart/core/rtl/nexa_uart_rx.v
ip/nexa_uart/core/rtl/nexa_apb_uart.v
