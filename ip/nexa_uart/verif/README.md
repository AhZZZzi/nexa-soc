# nexa_uart - mutation testing

```
python3 ip/nexa_uart/verif/mutate.py --n 45 --seed 1 --out report.md     # ~30 min on 1 CPU
python3 ip/nexa_uart/verif/mutate.py --n 45 --seed 1 --only 8,20,22      # re-run chosen mutants
```
Needs `iverilog`/`vvp` and Python 3. It changes one operator or constant at a time in the
RTL (core only), runs the core `+quick` testbench, then the three port testbenches, then
the full core testbench; a mutant that makes any of them fail (or hang) is *killed*.
A mutant that survives everything is either a hole in the tests or *equivalent* (no
visible effect). Each survivor has to be looked at.

## Results (v1.1)
| Run | Mutants | Killed | Survived | After triage |
|---|---|---|---|---|
| seed 1, first tests | 45 | 36 | 9 | 3 equivalent, **6 holes in the tests** |
| seed 1, after fixing the tests | 45 | 45 (the 6 re-run) | 3 | 3 equivalent |
| seed 2, new sample, improved tests | 40 | 34 | 6 | 5 equivalent, 1 sampling-tolerance |

Holes found and closed in `core/tb/tb_nexa_uart.v`:
1. TXD pin was never checked **while reset is asserted** (now checked, also in the mid-frame reset).
2. Noise test only injected a high pulse into zeros: added a **low pulse into ones** (majority filter).
3. W1C: nothing checked that writing 0 keeps a sticky bit: new test 21.
4. Baud reset value was never exercised with the generator enabled at reset release.
5. Receive timeout test was too coarse and partly vacuous: exact to one bit time at five
   alignments, "fires after the last char", and "a read restarts the timer".

Survivors that were accepted:
* reset values of registers that are always loaded before use (`cnt_q`, `db_q`, `pe_q`,
  `brk_q`, `shreg_q`, `stop2_q` ...) and a redundant clear of `stop_2nd_q`: not observable.
* `rx_uart.v` start-bit check at tick 7 instead of 8 (samples 1/16 bit earlier): still inside
  the tolerance of the receiver. Only a tighter skew test could tell, and that was not added.

Caveat: the first sample was used to improve the tests, so only the second sample is an
independent measure (85 % raw, 100 % of the non-equivalent, non-tolerance mutants). 85 mutants
out of the few hundred possible is a sample, not a proof.
