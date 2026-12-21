// =============================================================================
//  NEXA-SoC | nexa_uart_ss.f  -  UART sub-system (3 ports behind one instance)
//  Usage (run from the nexa/ root):  vlog -work work -f ip/nexa_uart/ss/nexa_uart_ss.f
//  Needs +incdir to ip/nexa_common/rtl for nexa_addr_map.vh (slot numbers).
// =============================================================================
+incdir+ip/nexa_common/rtl
-f ip/nexa_uart/uart0/nexa_uart0.f
-f ip/nexa_uart/uart1/nexa_uart1.f
-f ip/nexa_uart/gps/nexa_uart_gps.f
ip/nexa_uart/ss/rtl/nexa_uart_ss.v
