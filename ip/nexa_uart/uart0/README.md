# nexa_uart0 - UART0 (debug)

APB slot 5 (0x4000_5000). Debug console over the USB bridge. FIFO 8, no RTS/CTS pins, TX and RX are enabled out of reset so the boot ROM can print before firmware configures anything. 115200 baud, 8N1.

This folder holds only what is specific to this port: a thin wrapper
(`rtl/nexa_uart0_top.v`) that fixes the parameters of the shared core `ip/nexa_uart/core`
(`nexa_apb_uart`, register map in its header) and exposes only the pins it
needs: `rxd_i, txd_o, irq_o` plus the APB slave. No extra logic.

Baud at reset is computed from two parameters, `CLK_HZ` (default 100 MHz) and
`BAUD`: `round(CLK_HZ/BAUD) = 16*DIV + FRAC`. A different clock only needs `CLK_HZ`.

```
-f ip/nexa_uart/uart0/nexa_uart0.f           # filelist (pulls in the shared core)
ip/nexa_uart/uart0/sim/run_iverilog.sh        # batch regression, prints TB RESULT: PASS
ip/nexa_uart/uart0/sim/run_sim.sh             # QuestaSim with waves
scripts/lint.sh nexa_uart0_top ip/nexa_uart/uart0/nexa_uart0.f
```

Testbench `tb/tb_nexa_uart0.v`: reset values at 100 MHz; TX and RX with no configuration; exact bit time; RX threshold interrupt; FIFO-8 overrun.
It runs at a scaled clock so the simulation is short; the register reset values
at the real 100 MHz are checked on a second instance.

## v1.1
Two new outputs, `dma_rx_req_o` and `dma_tx_req_o` (level requests, leave open if unused),
and a read-only `VERSION` register at 0x34 (`0x0101_0000`). The receiver now captures the
frame format at the start bit. Register map: `../docs/nexa_uart_regs.md`.
