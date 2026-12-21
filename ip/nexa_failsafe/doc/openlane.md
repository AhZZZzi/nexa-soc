# nexa_failsafe — OpenLane notes

Status: **prepared, not run.** OpenLane and Yosys were not available while this IP
was written, so nothing below has been executed. Lint is done at SoC level, there is no
block-level lint script.

## Files
| file | purpose |
|---|---|
| `openlane/nexa_failsafe_macro.v` | wrapper that fixes the IP configuration through parameter defaults (edit there) |
| `openlane/config.json` | OpenLane 2 configuration |
| `openlane/config.tcl` | OpenLane 1 configuration (same content) |

Run from the `nexa/` root:
```
python3 -m openlane ip/nexa_failsafe/openlane/config.json      # OpenLane 2
```
For OpenLane 1 copy/point the design directory to `ip/nexa_failsafe/openlane/` (it reads `config.tcl`).

## Why it should go through the flow without edits
* Only the minimum variables are set (`DESIGN_NAME`, `VERILOG_FILES`, `CLOCK_PORT`,
  `CLOCK_PERIOD`) plus `DESIGN_IS_CORE=false` (hardening a macro) and a relative floorplan.
* No `` `include `` in any RTL file (OpenLane's `VERILOG_FILES` does not support it).
  Only the testbenches include `nexa_addr_map.vh`.
* Dependencies are listed explicitly with paths relative to the config: this IP plus
  `nexa_apb_regif.v` and `nexa_cdc_sync.v` (both plain Verilog, no includes).
* One clock, no gated or derived clock, no latch, no tri-state, no memory, no vendor cell,
  no SystemVerilog, no `initial` outside `` `ifndef SYNTHESIS ``.
* The wrapper `nexa_failsafe_macro` sets the configuration by parameter defaults, so no
  tool-specific parameter-override variable is needed.
* OpenLane generates its own SDC from `CLOCK_PORT` / `CLOCK_PERIOD` (I/O delay defaults
  to 20 % of the period, the same budget as `constraints/nexa_failsafe.sdc`), so no custom
  SDC is passed. `constraints/nexa_failsafe.sdc` is for Design Compiler / Genus / FPGA
  flows; do not give it to OpenLane (it uses collection commands the OpenLane base SDC
  avoids).

## Starting values and what to tune
| setting | value | note |
|---|---|---|
| `CLOCK_PERIOD` | 20 ns (50 MHz) | conservative first run; tighten after reading the timing report |
| `FP_CORE_UTIL` | 40 % | small block, leaves routing room; raise if the die is too sparse |
| `PL_TARGET_DENSITY` (OL1 only) | 0.45 | util + a few % |
| pins | ~120 | well within the perimeter of a ~200 x 200 um die (rough estimate) |

Estimated size: ~290 flops with the default macro configuration (`TICK_EXT=1`, no
window, no auto-disarm); ~180 with all lean options (see README). Flop count is a hand estimate from the RTL; check the Yosys `stat`.

## Configuration choices for the hardened block (edit `nexa_failsafe_macro.v`)
| parameter | macro default | effect |
|---|---|---|
| `TICK_EXT` | 1 | needs a tick on `tick_i` (nexa_apb_timer `tc_o[ch]`, periodic); 0 = self-contained |
| `HAS_WIN`, `HAS_AUTODIS` | 0 | remove window / auto-disarm logic |
| `HAS_DIAG`, `FIXED_LATCH`, `HAS_T2`, `TICK_FIXED` | 1, 0, 1, 0 | lean options: -~21, -NUM_SRC, -CNT_W, -TICK_W flops (see README) |
| `HB_SHARED` | 0 | 1 = one heartbeat timeout register for all sources (-(NUM_HB-1)*HB_W flops) |
| `APB_LIGHT` | 0 | 1 removes 33 flops but makes PRDATA combinational: only if the SoC APB path has margin |
| `NUM_HB`, `NUM_FLT`, `NUM_PREARM` | 3, 4, 4 | pins and flops scale with them |
| `CNT_W`, `HB_W`, `DEB_W` | 16, 12, 5 | counter widths |

## Reset-less datapath flops
The watchdog counter, all heartbeat / debounce counters, the auto-disarm counter and the
reset-hold counter have **no reset**. They are loaded every clock while their enable flop
(`en_q`, which does reset) is 0, so they hold a defined value before they can be used.
A flop without reset is a smaller library cell and shortens the reset net. In RTL
simulation these registers are X until the first clock edge during reset; the testbench
holds reset for several clocks and checks the outputs for X.

## Things I could not check
* OpenLane / Verilator / Yosys results (nothing was run).
* Verilator `-Wall` may report cosmetic warnings (unused helper wires such as `reg_rd`,
  intentional width extensions). Waive them in the flow rather than changing the logic.
* Variable names differ between OpenLane versions; only the stable minimum is used.
* Cell areas for the reset-less saving come from the sky130 HD library as I remember it
  (reset flop about 25 um2, plain flop about 20 um2): check the liberty file.
