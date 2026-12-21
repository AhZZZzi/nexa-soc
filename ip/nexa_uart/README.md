# nexa_uart - UART IP for NEXA-SoC (v1.1)

Shared core + three ports (UART0 debug, UART1 MAVLink radio, UART-GPS) + a sub-system
that plugs all of them into the SoC with one instance.

```
nexa_uart.f              whole IP (= ss/nexa_uart_ss.f)
core/                    nexa_apb_uart, baud, tx, rx  + tb + sim      (logic lives here)
uart0/  uart1/  gps/     thin wrappers: parameters + pins of one port + tb + sim
ss/                      nexa_uart_ss: the 3 ports behind one APB-vector interface + tb
regs/                    uart_regs.json (single source of the register map), gen_regs.py,
                         check_regs.py (RTL and testbenches must agree with it)
sw/nexa_uart_regs.h      generated C header for firmware (+ small init/putc/getc helpers)
docs/nexa_uart_regs.md   generated register document
formal/                  SymbiYosys proofs (TX, RX, top invariants, baud)
verif/mutate.py          mutation campaign (checks that the tests can fail)
pd/                      physical-design notes, SDC template, pd_check.py, pd_report.txt
```

## Ports at a glance
| Port | Wrapper | Pins | FIFO | Flow | Reset baud |
|------|---------|------|------|------|-----------|
| uart0 | `nexa_uart0_top` | rxd, txd | 8 | no | 115200, TX+RX on |
| uart1 | `nexa_uart1_top` | rxd, txd, cts_n, rts_n | 64 | RTS/CTS | 57600, off |
| gps | `nexa_uart_gps_top` | rxd, txd | 32 | no | 9600, RX on |

Every wrapper also has `dma_rx_req_o` / `dma_tx_req_o` (level requests, leave open).
Version register at 0x34 reads `0x0101_0000` (v1.1).

## Verification summary (what was actually run)
* Simulation, all with a self-checking testbench: core 9691 checks (21 test groups),
  uart0 50, uart1 136, gps 89, ss 1393; Icarus 11 and 12, QuestaSim (on the previous
  revision, see the note below).
* Formal: TX and RX properties proven unbounded, top invariants proven by k-induction,
  baud proven exhaustively to a bounded depth. See `formal/README.md` for the limits.
* Equivalence (Yosys `equiv`) of the v1.0 and v1.1 baud and TX modules; RX is not
  equivalent by design (it now captures the frame format at the start bit).
* Mutation testing: see `verif/README.md`.
* Lint (Verilator): no errors. Synthesis (Yosys generic): no latch, one clock, one reset
  (`pd/pd_report.txt`).
* **Not done**: QuestaSim run of the v1.1 testbenches, gate-level simulation, a real
  synthesis / STA / DFT / CDC run, code coverage.

## Changing the IP safely (checklist)
1. Register change: edit `regs/uart_regs.json`, then `python3 regs/gen_regs.py` and
   `python3 regs/check_regs.py`; update the RTL and the testbench constants.
2. Run the four regressions: `core/sim`, `uart0/sim`, `uart1/sim`, `gps/sim`, `ss/sim`
   (`run_iverilog.sh`).
3. If the TX / RX / FIFO logic changed: re-run `formal/` (commands in `formal/README.md`).
4. Add a test for the new behaviour, then run `python3 verif/mutate.py` to see whether the
   tests would notice if it broke. Fix the survivors that are not equivalent.
5. `python3 pd/pd_check.py <top> <filelist>` for each top, refresh `pd/pd_report.txt`.
6. Bump `IP_VERSION` in `core/rtl/nexa_apb_uart.v` and `version` in the JSON.
