# nexa_uart - formal verification (SymbiYosys)

Needs: `yosys`, `sby` (SymbiYosys), the solver `yices-smt2`, and `yosys-abc`.
(Ubuntu's apt does not ship SymbiYosys / yices: use the OSS CAD Suite, or build from
source.) Run from this folder:

```
sby -f f_tx.sby  pdr      # unbounded proof
sby -f f_tx.sby  cover
sby -f f_rx.sby  pdr      # majority sampling ON
sby -f f_rx.sby  pdr_nomaj
sby -f f_rx.sby  cover
sby -f f_top.sby prove    # k-induction
sby -f f_top.sby cover
sby -f f_baud.sby bmc     # bounded, exhaustive over DIV / FRAC (DIV_W = 2)
sby -f f_baud.sby cover
```

| Wrapper | What is proven | Strength |
|---|---|---|
| `f_tx.v`  | frame length = 16*(start+data+parity+stop) ticks; the line at the middle of every bit equals the reference bit; `busy` = model; `done` once per frame; idle line high; break forces low. Inputs completely free: any tick pattern, format / data / go / break changing on any cycle | **unbounded** (PDR) |
| `f_rx.v`  | no two `valid_o` in a row; no bits above the frame width captured at the start bit; no parity error without parity; break implies framing error and zero data; `en_i` low stops the receiver. Free line, free ticks, free configuration | **unbounded** (PDR), both majority modes |
| `f_top.v` + `ifdef FORMAL` in `nexa_apb_uart.v` | FIFO level never above the depth; `full == (level == DEPTH)`; `empty == (level == 0)`; never push into a full FIFO; `pready` always 1. Free, protocol-legal APB master | **unbounded** (k-induction) |
| `f_baud.v` | tick gap is DIV or DIV+1; any 16 consecutive gaps add up to 16*DIV+FRAC; `tick_bit` is every 16th tick; no tick when DIV = 0 or disabled | **bounded** (depth 135), exhaustive over all DIV/FRAC but only DIV_W = 2 |

`cover` tasks prove the properties are not vacuous (frames of every kind complete).

## Limits (read before trusting)
* The RX wrapper checks the **character interface** (safety). Bit-exact reception of
  correct frames is checked by simulation (`core/tb`), not formally.
* The baud proof uses DIV_W = 2; the arithmetic is width-independent but the proof does
  not cover 16 bits.
* The formal top uses FIFO depth 4.
* Negative controls: bugs injected into the RTL were caught by these wrappers (8 of 9;
  the one that survived, a wrong flush condition, is a liveness behaviour that the formal
  top does not state and the simulation test 8 covers).
