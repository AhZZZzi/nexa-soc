# nexa_uart1 - UART1 (MAVLink radio)

APB slot 6 (0x4000_6000). MAVLink telemetry radio. FIFO 64, RTS/CTS: RTS stops the radio when only 4 entries are free, CTS holds back a new frame (a running frame is never cut). 57600 baud, 8N1, disabled at reset (firmware enables).

This folder holds only what is specific to this port: a thin wrapper
(`rtl/nexa_uart1_top.v`) that fixes the parameters of the shared core `ip/nexa_uart/core`
(`nexa_apb_uart`, register map in its header) and exposes only the pins it
needs: `rxd_i, txd_o, cts_n_i, rts_n_o, irq_o` plus the APB slave. No extra logic.

Baud at reset is computed from two parameters, `CLK_HZ` (default 100 MHz) and
`BAUD`: `round(CLK_HZ/BAUD) = 16*DIV + FRAC`. A different clock only needs `CLK_HZ`.

```
-f ip/nexa_uart/uart1/nexa_uart1.f           # filelist (pulls in the shared core)
ip/nexa_uart/uart1/sim/run_iverilog.sh        # batch regression, prints TB RESULT: PASS
ip/nexa_uart/uart1/sim/run_sim.sh             # QuestaSim with waves
scripts/lint.sh nexa_uart1_top ip/nexa_uart/uart1/nexa_uart1.f
```

Testbench `tb/tb_nexa_uart1.v`: reset values; safe reset; exact bit time with fractional divisor; 40-byte TX packet; CTS; RTS at 60 of 64; RX threshold interrupt.
It runs at a scaled clock so the simulation is short; the register reset values
at the real 100 MHz are checked on a second instance.

## v1.1
Two new outputs, `dma_rx_req_o` and `dma_tx_req_o` (level requests, leave open if unused),
and a read-only `VERSION` register at 0x34 (`0x0101_0000`). The receiver now captures the
frame format at the start bit. Register map: `../docs/nexa_uart_regs.md`.
