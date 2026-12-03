// =============================================================================
//  NEXA-SoC | nexa_uart.f  -  whole UART IP: shared core + the three ports
//  Usage (run from the nexa/ root):  vlog -work work -f ip/nexa_uart/nexa_uart.f
//  Need only one port? List core/nexa_uart_core.f + that port's .f instead:
//    -f ip/nexa_uart/uart0/nexa_uart0.f      (debug console)
//    -f ip/nexa_uart/uart1/nexa_uart1.f      (MAVLink radio)
//    -f ip/nexa_uart/gps/nexa_uart_gps.f     (GPS module)
// =============================================================================
-f ip/nexa_uart/uart0/nexa_uart0.f
-f ip/nexa_uart/uart1/nexa_uart1.f
-f ip/nexa_uart/gps/nexa_uart_gps.f
