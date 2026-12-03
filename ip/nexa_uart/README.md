# nexa_uart - UART IP (shared core + three ports)

```
ip/nexa_uart/
  nexa_uart.f          whole IP (core + the three ports)
  core/                shared logic, verified once: nexa_apb_uart, baud, tx, rx
    rtl/ tb/ sim/ nexa_uart_core.f README.md   (register map: header of nexa_apb_uart.v)
  uart0/               debug console (USB), APB slot 5   0x4000_5000
  uart1/               MAVLink radio, RTS/CTS,  slot 6   0x4000_6000
  gps/                 GPS module, RX-first,    slot 7   0x4000_7000
    each: rtl/<wrapper>.v  tb/  sim/  <port>.f  README.md
```

Each port folder is a thin wrapper around `core/` that only fixes parameters
(FIFO depth, flow control, reset baud, reset enable bits) and exposes just the
pins that port needs. The logic is in `core/`, so a bug is fixed in one place.

| Port | Wrapper module | Pins | FIFO | Flow | Reset baud |
|------|----------------|------|------|------|-----------|
| uart0 | `nexa_uart0_top` | rxd, txd | 8 | no | 115200, TX+RX on |
| uart1 | `nexa_uart1_top` | rxd, txd, cts_n, rts_n | 64 | RTS/CTS | 57600, off |
| gps | `nexa_uart_gps_top` | rxd, txd | 32 | no | 9600, RX on |

Use only some ports: list `core/nexa_uart_core.f` plus the `.f` of the ports
you want (see the comment in `nexa_uart.f`); the others are never compiled.

Regression (from anywhere, prints `TB RESULT: PASS`):

```
ip/nexa_uart/core/sim/run_iverilog.sh
ip/nexa_uart/uart0/sim/run_iverilog.sh
ip/nexa_uart/uart1/sim/run_iverilog.sh
ip/nexa_uart/gps/sim/run_iverilog.sh
```
