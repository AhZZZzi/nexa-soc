# nexa_failsafe — physical design notes (ASIC layout / portability)

All figures marked "estimate" are hand counts from the RTL, not tool results.
No synthesis or P&R tool was available while writing this IP; run your flow once
and compare.

## Structure
```
nexa_apb_failsafe            top (APB regs, latch, severity, reset cause, tick)
 |- nexa_apb_regif           shared APB front-end (existing project block)
 |- nexa_failsafe_wdt        2-stage windowed watchdog
 |- nexa_failsafe_mon        heartbeat + debounced fault monitors
 |- nexa_failsafe_arm        arm / disarm FSM
 `- nexa_cdc_sync (optional) only when IN_SYNC >= 2 (existing project block)
```
Recommended: flatten the four failsafe modules into one block for P&R (they are
small), keep `nexa_cdc_sync` as a separate, `dont_touch` cell group so the library
synchroniser can be swapped in without touching this RTL.

## Clock / reset
* One clock `clk`. No generated, divided or gated clock: the 1 ms-style `tick` is a
  clock-ENABLE pulse (a flop output used as data/enable), so CTS sees a single net.
* `rst_n`: async assert, active low, release must be synchronous (reset controller).
  `por_n`: same, drives only the 2 reset-cause flops. Single-reset SoC: tie `por_n = rst_n`.
* Control and configuration flops are plain D flops with async reset (no set, no
  enable-latch, no negedge flop), constant reset values only, so any library DFFR works.
  Datapath counters are plain D flops without reset (see below).
* Reset state is safe: DISARMED, `motor_en_o = 0`, `fs_action_o = 0`, `wdt_rst_req_o = 0`.

## Size (estimate, flops incl. APB front-end)
| configuration | flops |
|---|---|
| default (internal tick, window, auto-disarm, diagnostics) | ~375 |
| macro: `TICK_EXT=1`, no window, no auto-disarm | ~290 |
| + `HAS_DIAG=0` (no IRQ / sticky diagnostics) | ~265 |
| + `FIXED_LATCH=1`, `HAS_T2=0` | ~240 |
| + `APB_LIGHT=1` | ~205 |
| + `HB_SHARED=1` | ~180 |
| tiny: 2 HB, 2 FLT, 2 pre-arm, `CNT_W=12`, `HB_W=10`, all options above | ~125 |

| option | what is removed | what you lose |
|---|---|---|
| `TICK_EXT=1` | internal divider (2*TICK_W+1 flops) | needs a tick from the SoC (timer `tc_o`) |
| `TICK_FIXED=1` | `TICK_DIV` register (TICK_W flops) | tick period fixed at `TICK_DIV_RST` |
| `HAS_WIN=0` | window register + comparator | no windowed watchdog |
| `HAS_AUTODIS=0` | auto-disarm register + counter | no auto-disarm after landing |
| `HAS_T2=0` | `WDT_T2` register (CNT_W flops) | stage 2 lasts as long as stage 1 |
| `FIXED_LATCH=1` | `SRC_LATCH` register (NUM_SRC flops) | sources can not follow the live input (no auto-resume) |
| `HAS_DIAG=0` | IRQ + sticky flags (~21 flops, ~28 after synthesis sweeps dead logic) | no `irq_o`, no ARM_FAIL / BAD_KICK / IRQ regs |
| `HB_SHARED=1` | `(NUM_HB-1)*HB_W` flops | one heartbeat timeout for all sources |
| `APB_LIGHT=1` | registered PRDATA/PSLVERR (33 flops) | combinational PRDATA, needs bus timing margin |

Registers of removed features read 0 and ignore writes without a bus error (read `CAP3`
bits 8-16). `fs_active_o` / `fs_kill_o` are decoded from the 2-bit `fs_action` flop, so they
cost no flops of their own (v1.3).

What makes it light:
* every counter is a down counter: decrement + zero detect, **no magnitude comparator**
  (only the optional watchdog window keeps one: `HAS_WIN = 1`);
* `TICK_EXT = 1` drops the internal divider (2*TICK_W + 1 flops, one wide decrementer);
* `HAS_WIN = 0`, `HAS_AUTODIS = 0` remove their register, counter and comparator;
* `APB_LIGHT = 1` removes the 32-bit registered PRDATA and PSLVERR (33 flops);
* separate widths: `HB_W` (heartbeats), `DEB_W` (debounce), `CNT_W` (watchdog), `TICK_W`;
* the reset-hold counter is sized from `RST_HOLD` (4 bits for 16, was 16);
* datapath counters have **no reset** (smaller library flop, less reset fanout):
  they are loaded while `en_q = 0` and `en_q` resets to 0;
* removed features are generate-ed away, no constant flops are left for the tool to prune.

## Timing
* Longest paths (estimate): counter decrement + zero detect (`CNT_W` bits, no
  comparator) in `wdt` / `mon` / `arm`; the optional window compare
  (`cnt > win`); and APB address decode -> read mux -> `prdata` flop in the SETUP
  phase (12-bit decode, ~25 sources).
* All outputs (`armed_o`, `motor_en_o`, `fs_*`, `wdt_rst_req_o`, `irq_o`, APB
  `prdata` / `pslverr`) come straight from flops. Inputs go into flops or the
  optional synchroniser first, except the APB write path (`pwdata` -> register),
  which has one level of strobe merge.
* High-fanout nets: `tick_q` (to all counters), `wd_m` / `strb_mask` (to all RW
  registers). Let CTS/placement buffer them; no manual duplication needed.
* No combinational path from an input to an output, no latches, no loops.
* SDC: `constraints/nexa_failsafe.sdc` (same template as timer/PLIC).

## CDC
* Only crossings: (a) `rst_n` / `por_n` release (outside this block),
  (b) level inputs when `IN_SYNC >= 2`, through `nexa_cdc_sync`,
  (c) `alive_i`: must already be a synchronous pulse of >= 1 clk.
* The reset-cause flop (por domain) is clocked by the same `clk`; there is no
  clock crossing, only a reset-domain difference.

## DFT / test
* Scan-friendly: single clock, no gated clock, no latch, no internal tri-state.
* Async resets come only from ports: add the usual scan reset bypass in the flow.

## Floorplan hints
* Pin groups: APB (psel .. pslverr), monitored inputs, status outputs.
* Output flops can sit near the boundary: `motor_en_o` / `fs_kill_o` go to the
  PWM/Mixer, `wdt_rst_req_o` to the reset controller.

## Portability checklist (checked)
* Verilog-2001 only: no SystemVerilog, no `$clog2`, no `initial` in RTL, no `real`.
* No vendor primitives, RAM/ROM macros, PLL, `altera_*`, `GOWIN_*`.
* Testbench-only display checks are under `` `ifndef SYNTHESIS ``.
* Identifier / balance check script run on all RTL and TB files (no undeclared names).
* NOT done (no tool available): simulation, Verilator/Spyglass lint, synthesis.

## Timing path inventory (estimate from logic depth, NOT measured)
No STA was run. The numbers are gate levels counted from the RTL; use them to know where
to look in the first real timing report.

| # | path | levels (est.) | note |
|---|---|---|---|
| 1 | `paddr` -> address decode -> read mux -> `prdata` flop (regif samples in SETUP) | ~9-10 | longest by a small margin; grows with `NUM_HB` (HB read mux) |
| 2 | `mon trig` -> `trig_en` -> `act_src` -> action decode -> OR over `NUM_SRC` -> priority -> `fs_action_q` | ~8-10 | grows with `NUM_SRC` |
| 3 | counter decrement + zero detect + load mux (`CNT_W` / `HB_W` bits) | ~7-8 | all counters |
| 4 | window compare `cnt > win` -> `kick_ok` -> counter load | ~9 | only when `HAS_WIN = 1` |
| 5 | pre-arm reduction -> `arm_ok` -> FSM next state | ~8 | |
| 6 | `APB_LIGHT=1`: `paddr` -> read mux -> `prdata` output | ~10 + output delay | slowest option, optional |

All paths are within a few levels of each other: there is no single outlier, so there is
nothing to fix "for free". Every further speed-up is a pipeline stage that costs flops:

| if the block limits the clock | change | cost |
|---|---|---|
| path 1 | keep `APB_LIGHT = 0`; reduce `NUM_HB` or use `HB_SHARED = 1` (removes the HB read mux) | none / functionality |
| path 2 | register `act_src` (one more clock of failsafe reaction) | `NUM_SRC` flops |
| path 4 | register the window decision (window edge moves by one clock) | 1 flop |
| paths 3, 5 | none expected | |

Rough expectation (hedged, from depth only): this block should not be the limiting block
of the SoC at tens-of-MHz to ~100 MHz clocks, either on FPGA or on sky130-class ASIC.
Measure first: constrain the SoC clock, compile, and look at the worst paths whose
endpoint is under `u_failsafe` (Quartus: Timing Analyzer `report_timing -to` the
`*u_failsafe*` registers). Send that report and the specific path gets optimised.
