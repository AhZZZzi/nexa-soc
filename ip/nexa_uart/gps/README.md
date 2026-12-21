# nexa_uart_gps - UART-GPS

APB slot 7 (0x4000_7000). GPS module. Mostly receive: RX enabled at reset, TX off until firmware sends a configuration command. FIFO 32, no flow control. 9600 baud, 8N1. End of an NMEA sentence is detected with the RX timeout register (set RX_TMO = 20 bit times, enable the RX_TMO interrupt).

This folder holds only what is specific to this port: a thin wrapper
(`rtl/nexa_uart_gps_top.v`) that fixes the parameters of the shared core `ip/nexa_uart/core`
(`nexa_apb_uart`, register map in its header) and exposes only the pins it
needs: `rxd_i, txd_o, irq_o` plus the APB slave. No extra logic.

Baud at reset is computed from two parameters, `CLK_HZ` (default 100 MHz) and
`BAUD`: `round(CLK_HZ/BAUD) = 16*DIV + FRAC`. A different clock only needs `CLK_HZ`.

```
-f ip/nexa_uart/gps/nexa_uart_gps.f           # filelist (pulls in the shared core)
ip/nexa_uart/gps/sim/run_iverilog.sh        # batch regression, prints TB RESULT: PASS
ip/nexa_uart/gps/sim/run_sim.sh             # QuestaSim with waves
scripts/lint.sh nexa_uart_gps_top ip/nexa_uart/gps/nexa_uart_gps.f
```

Testbench `tb/tb_nexa_uart_gps.v`: reset values; NMEA sentence with no configuration; end of sentence by RX timeout; TX off at reset; FIFO-32 overrun.
It runs at a scaled clock so the simulation is short; the register reset values
at the real 100 MHz are checked on a second instance.

## v1.1
Two new outputs, `dma_rx_req_o` and `dma_tx_req_o` (level requests, leave open if unused),
and a read-only `VERSION` register at 0x34 (`0x0101_0000`). The receiver now captures the
frame format at the start bit. Register map: `../docs/nexa_uart_regs.md`.
