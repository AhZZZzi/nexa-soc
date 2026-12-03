# nexa_uart - APB UART (UART0 / UART1 / UART-GPS)

Shared core. Each port has its own folder with a thin wrapper, its own
testbench and sim scripts: `../uart0` (debug), `../uart1` (MAVLink
radio), `../gps` (GPS). The wrappers only fix the parameters; the
logic lives here and is verified once.
Slots already reserved in `nexa_addr_map.vh`: UART0 = 5 (0x4000_5000),
UART1 = 6 (0x4000_6000), UART_GPS = 7 (0x4000_7000).

## Hierarchy (each file does one thing)

```
nexa_apb_uart            APB regs, FIFOs glue, irq, flow control   (top)
 |- nexa_apb_regif       (shared) APB -> simple register bus
 |- nexa_uart_baud       fractional 16x tick + 1x tick, no divider
 |- nexa_sync_fifo x2    (shared) TX 8b, RX 11b {brk,fe,pe,data}
 |- nexa_uart_tx         START / DATA / PAR / STOP FSM, glitch-free pin
 |- nexa_uart_rx         sync + 16x oversampling, majority-of-3, errors
 `- nexa_cdc_sync x2     (shared) RXD and CTS inputs
```

## Parameters

| Parameter     | Default | Meaning |
|---------------|---------|---------|
| FIFO_ADDR_W   | 4       | FIFO depth 2**N (1..8) |
| DIV_W         | 16      | integer divisor width (8..16), smaller = less area |
| SYNC_STAGES   | 2       | input synchroniser depth |
| RX_MAJORITY   | 1       | 3-sample majority per bit (noise filter) |
| HAS_FLOW      | 1       | 0 removes RTS/CTS logic, pins tied off |
| RTS_MARGIN    | 2       | RTS stops when free space <= margin |
| DIV_RESET / FRAC_RESET | 54 / 4 | baud at reset: 100 MHz -> 115200 |
| CTRL_RESET    | 0       | enable bits at reset (0 = safe) |

Baud = fclk / (16 * (DIV + FRAC/16)).  100 MHz, 115200: DIV=54, FRAC=4.
Register map: see the header of `rtl/nexa_apb_uart.v`.

## Portability / ASIC notes

* Plain Verilog-2001, no SystemVerilog, no vendor primitive, no latch, no
  tri-state, no `initial` in synthesisable code.
* Single clock domain. The only asynchronous inputs (RXD, CTS_N) go through
  `nexa_cdc_sync`: for ASIC replace that module body with the library
  synchroniser, ports unchanged.
* Every output pin (TXD, RTS_N, IRQ) is a flop: glitch-free, can feed a pad.
* Reset is asynchronous active-low, same as the rest of NEXA. Only control
  state is reset; FIFO storage is not (read data is masked when empty).
* FIFO storage is a flop array (`nexa_sync_fifo`). For deep FIFOs swap it for
  an SRAM macro behind the same ports.
* No wide arithmetic: biggest adder is the DIV_W counter. Each statement is a
  small named wire so timing paths are easy to read and constrain.
* Pad ring side: `rxd_i`, `txd_o`, `cts_n_i`, `rts_n_o` separate, no inout.

Generic Yosys synthesis of `nexa_apb_uart` (defaults): ~540 flops of which
304 are FIFO storage, ~2000 simple gates, 0 latches.

## Integration (board top / nexa_soc)

```verilog
nexa_apb_uart #(.FIFO_ADDR_W(4)) u_uart0 (
    .clk(clk), .rst_n(rst_n),
    .psel(apb_psel[`NEXA_APB_UART0]), .penable(apb_penable),
    .pwrite(apb_pwrite), .paddr(apb_paddr[11:0]),
    .pwdata(apb_pwdata), .pstrb(apb_pstrb),
    .prdata(u0_prdata), .pready(u0_pready), .pslverr(u0_pslverr),
    .rxd_i(uart0_rxd), .txd_o(uart0_txd),
    .cts_n_i(1'b0), .rts_n_o(),
    .irq_o(uart0_irq)
);
```

Then (1) OR the slot's response into `ext_prdata / ext_pready / ext_pslverr`
(as `de10_top.v` does for the GPIO slot), (2) add `NEXA_APB_UART0` to
`NEXA_APB_SLOT_EN` in `nexa_addr_map.vh`, (3) route `uartN_irq` to the PLIC
or to a free PicoRV32 irq line. Not done here on purpose: it changes the SoC.

## Firmware example (C)

```c
#define UART0 0x40005000u
#define R(o)  (*(volatile unsigned *)(UART0 + (o)))
void uart_init(void){ R(0x10) = (4u<<16) | 54u;  /* 115200 @100 MHz */
                      R(0x0C) = 3u;              /* 8N1 */
                      R(0x08) = 3u; }            /* TX_EN | RX_EN */
void uart_putc(char c){ while (R(0x04) & 1u) ; R(0x00) = c; }  /* TX_FULL */
int  uart_getc(void){ while (R(0x04) & 8u) ; return R(0x00) & 0xFF; } /* RX_EMPTY */
```

## Verify

```
ip/nexa_uart/core/sim/run_iverilog.sh        # batch, prints TB RESULT: PASS
ip/nexa_uart/core/sim/run_sim.sh             # QuestaSim GUI with waves
scripts/lint.sh nexa_apb_uart ip/nexa_uart/core/nexa_uart_core.f
scripts/synth_check.sh nexa_apb_uart ip/nexa_uart/core/nexa_uart_core.f
```
