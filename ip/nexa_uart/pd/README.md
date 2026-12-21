# nexa_uart - physical design notes

Everything here was checked with **Yosys generic synthesis only** (no PDK, no real
timing). Treat the numbers as relative sizes, not as sign-off data.

```
python3 ip/nexa_uart/pd/pd_check.py <top> <filelist.f>     # structural rules + size
```
`pd_check.py` fails on: latches, tri-states, combinational loops, more than one clock
net, more than one reset net, synchronous-reset flops, initial values. All UART tops
pass (see `pd_report.txt`, regenerate it after every RTL change).

## What the block looks like to the back end

| Item | State |
|---|---|
| Clock | one clock, `clk`; no derived, divided or gated clock inside |
| Reset | one asynchronous active-low `rst_n`; release must be synchronous to `clk` (SoC reset controller) |
| Flops | all control flops have async reset; the only flops without reset are the two FIFO storage arrays |
| Asynchronous inputs | `rxd_i`, `cts_n_i`: each goes straight into a 2-flop `nexa_cdc_sync`. Nothing else crosses a domain |
| Outputs to pads | `txd_o`, `rts_n_o`, `irq_o`, `dma_*_req_o` are flop outputs (glitch-free) |
| Bus | APB, registered read data, no wait states, `pready` tied high |
| Tri-state / inout | none |

## Constraints
`nexa_uart.sdc` is a template (clock, APB delays, false paths on the pins that are
asynchronous, how to protect the synchroniser flops). It has **not** been run through
a real STA tool: check every pattern against your hierarchy names.

## Things to decide at floorplan time
1. **Synchronisers**: keep `sh_q` of every `nexa_cdc_sync` (`dont_touch`, no retiming)
   and place the two flops next to each other. If your library has a synchroniser cell,
   replace the body of `nexa_cdc_sync.v` only; the ports do not change.
2. **FIFO storage**: `nexa_sync_fifo` is a flop array with asynchronous read. For the
   default core this is 304 of 548 flops; for UART1 (depth 64) it is 1216 flops plus a
   64:1 read mux per bit. If that is too big, the replacement must keep the same ports
   (`wr_en_i`, `wr_data_i`, `rd_valid_o`, `rd_ready_i`, `rd_data_o`, `count_o`) and the
   first-word-fall-through behaviour (the APB read samples the FIFO head in the setup
   phase). A synchronous-read macro therefore needs a first-word register. **This swap has
   not been tried**: after it, re-run all regressions and `formal/`.
3. **Hierarchy**: the three ports share the same core, so they are three copies of the
   same logic. Keep the core as a hard hierarchy only if you want identical macros;
   otherwise flatten.
4. **Unused ports**: instantiate only the ports you need (`EN_UART0/1/GPS` in
   `nexa_uart_ss`). A switched-off port costs nothing and its slot still answers.
5. **Power**: control registers use enable flops (no clock gating inside). The baud
   generator stops when TX and RX are both disabled and the transmitter is idle. A block-level clock gate in the
   SoC is possible but needs an "idle" indication that the UART does not export yet
   (candidate for a future minor version).
6. **Scan**: no gated clock, no latch, async reset only from `rst_n`, so a standard scan
   insertion works. The reset must be controllable in test mode (SoC level).

## Critical paths (generic gates, from `pd_check.py`)
Measured on the default core: the longest path is **29 generic gates**. It starts at the
baud counter (`u_baud.cnt_q`), goes through the compare-to-zero that makes `tick16`,
through the transmitter's frame-start condition and the FIFO pop, and ends in the FIFO
level adder. So `tick16` is a combinational signal that fans out to the whole UART.
Other paths: baud generator alone 18, TX and RX state machines 9–10.
At 100 MHz none of this is a concern. If the clock goes much higher, the first thing to
do is to **register `tick16`** (compute "counter will be zero next cycle" and put the
result in a flop). That keeps the baud period exact but delays the ticks by one cycle,
so it needs: a new `f_baud` proof, a re-run of every regression and an updated
equivalence argument (the new tick is not cycle-identical to the old one). It was not
done because it is not needed at the current clock.

## What was **not** done
No synthesis with a real library, no STA, no power estimate, no DFT insertion, no CDC
tool run (the structural CDC is just the two synchronisers above). Do those before
freezing the RTL.
