# nexa_failsafe — failsafe / watchdog / arm controller

APB slot `NEXA_APB_FAILSAFE` = 19 (base `0x4001_3000`). Same conventions as
`nexa_timer` / `nexa_plic`: IEEE 1364-2001 Verilog, `nexa_apb_regif` front-end,
registered outputs, no vendor primitives, no latches, no gated clocks.

## Why it is hardware-autonomous
`motor_en_o`, `fs_action_o` and `fs_kill_o` come from flops fed only by timers and
input pins. If the PicoRV32 hangs, the heartbeat / watchdog still cuts the motors.

```
 alive_i[NUM_HB]  --> nexa_failsafe_mon --+
 flt_i[NUM_FLT]   -->  (timeout / debounce)|--> latch (SRC_STAT) --> action table
 WDT stage>=1     --> nexa_failsafe_wdt ---+     (SRC_ACT: 0 none,1 hold,2 land,3 kill)
                                                      |
                                    fs_action_o / fs_active_o / fs_kill_o
                                                      |
 cmd (ARM_CMD key) / rc_arm_i / prearm_i / thr_low_i --> nexa_failsafe_arm --> armed_o, motor_en_o
 WDT stage 2 --> wdt_rst_req_o (to reset controller) + KILL
```

## Files
| file | role |
|---|---|
| `rtl/nexa_failsafe_wdt.v` | 2-stage windowed watchdog counter |
| `rtl/nexa_failsafe_mon.v` | heartbeat timeouts + debounced fault inputs |
| `rtl/nexa_failsafe_arm.v` | arm/disarm FSM (DISARMED/ARMED/FAILSAFE/LOCKOUT) |
| `rtl/nexa_apb_failsafe.v` | top: APB registers, latch, severity, reset cause |
| `tb/tb_nexa_failsafe.v` | self-checking unit TB (prints `TB RESULT: PASS/FAIL`) |
| `tb/tb_nexa_failsafe_bus.v` | bus-fit TB: real `nexa_apb_mux` + `nexa_apb_timer` + failsafe in slot 19 |
| `doc/physical_design.md` | layout / CDC / DFT / size notes |
| `doc/openlane.md`, `openlane/` | OpenLane wrapper and configs (optional, layout is not needed yet) |
| `sim/` | QuestaSim scripts with waveform: `run_sim.sh` (unit TB), `run_sim.sh bus` (bus TB) |
| `nexa_failsafe_tb.f` | filelist for both TBs |
| `constraints/nexa_failsafe.sdc` | portable SDC |
| `nexa_failsafe.f` | filelist |

## Parameters
| name | default | meaning |
|---|---|---|
| `NUM_HB` | 3 | heartbeat sources (RC, MAVLink, GPS ...), 1..16 |
| `NUM_FLT` | 4 | debounced fault inputs (batt low/crit, IMU, geofence), 1..14 |
| `NUM_PREARM` | 4 | pre-arm check inputs, 1..31 |
| `CNT_W` | 16 | watchdog + auto-disarm counters/registers (ticks), 4..31 |
| `HB_W` | 12 | heartbeat counters/registers (ticks), 4..31 |
| `DEB_W` | 5 | debounce counters (ticks), 2..31 |
| `TICK_W` | 17 | internal tick divider width, 8..31 |
| `TICK_EXT` | 0 | 1 = use `tick_i` (e.g. timer `tc_o[0]`), no internal divider |
| `HAS_WIN` | 1 | 0 = no watchdog window register/comparator |
| `HAS_AUTODIS` | 1 | 0 = no auto-disarm register/counter |
| `HAS_DIAG` | 1 | 0 = no IRQ and no sticky diagnostics (`irq_o = 0`) |
| `FIXED_LATCH` | 0 | 1 = every source always latched, no `SRC_LATCH` register |
| `HAS_T2` | 1 | 0 = no `WDT_T2` register, stage 2 lasts as long as stage 1 |
| `TICK_FIXED` | 0 | 1 = constant tick divider, no `TICK_DIV` register (with `TICK_EXT=0`) |
| `HB_SHARED` | 0 | 1 = one timeout register for all heartbeat sources (`HB_TMO[i]` alias); saves `(NUM_HB-1)*HB_W` flops |
| `APB_LIGHT` | 0 | 1 = combinational PRDATA/PSLVERR, no `nexa_apb_regif` (-33 flops); needs timing margin on the SoC APB path |
| `IN_SYNC` | 0 | 0 = inputs already synchronous, >=2 = `nexa_cdc_sync` stages |
| `RST_HOLD` | 16 | clocks `wdt_rst_req_o` stays high (counter sized automatically) |
| `WDT_EXP_KILL` | 1 | WDT stage 2 forces KILL |
| `TICK_DIV_RST` | 99999 | reset value of TICK_DIV (1 ms @ 100 MHz, needs TICK_W >= 17) |
| `MON_EN_RST`, `WDT_EN_RST` | 0 | burn-in enable at reset |
| `WDT_T1_RST`, `WDT_T2_RST`, `HB_TMO_RST` | 1000/1000/500 | reset timeouts (ticks) |
| `SRC_EN_RST`, `ACT_RST_VAL` | 0 | burn-in source enables / actions |

`NUM_SRC = NUM_HB + NUM_FLT + 1 <= 31` (the +1 is the watchdog source).

Registers of a removed feature (`HAS_WIN=0`, `HAS_AUTODIS=0`, `TICK_EXT=1`) read 0 and
ignore writes without a bus error, so one driver runs on every configuration
(read `CAP3` at 0xF0C to see what is present).

### Size knobs (estimate, flops incl. the APB front-end)
| configuration | flops |
|---|---|
| default (internal tick, window, auto-disarm, diagnostics) | ~375 |
| macro: `TICK_EXT=1`, no window, no auto-disarm | ~290 |
| + `HAS_DIAG=0` (no IRQ / sticky diagnostics) | ~265 |
| + `FIXED_LATCH=1`, `HAS_T2=0` | ~240 |
| + `APB_LIGHT=1` | ~205 |
| + `HB_SHARED=1` | ~180 |
| tiny: 2 HB, 2 FLT, 2 pre-arm, `CNT_W=12`, `HB_W=10`, all options above | ~125 |

Hand count of the RTL registers (before synthesis), not tool results.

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

### Sharing the tick with the SoC (saves 2*TICK_W+1 flops)
`nexa_apb_timer` already outputs `tc_o[ch]`, a 1-clock pulse per match. Program one
timer channel periodic at 1 ms and connect `tc_o[0]` to `tick_i` with `TICK_EXT = 1`.
With `TICK_EXT = 0` the IP is self-contained and `tick_o` can feed other blocks.

## Register map (offsets from the slot base)
See the header of `rtl/nexa_apb_failsafe.v` (single source of truth). Key rules:
* `ARM_CMD`: write `0xA5A5_000x`, x = 0 DISARM / 1 ARM / 2 KILL / 3 CLEAR, full word strobe.
* `WDT_KICK`: write `0x5AFE_C0DE`, full word strobe. Wrong key -> `WDT_STAT.BAD_KICK`.
* A wrong key is NOT a PSLVERR (regif samples PSLVERR before PWDATA is used); it sets a flag.
* `WDT_CTRL.LOCK` freezes all WDT registers until `rst_n`.
* All counters are down counters; `WDT_CNT` reads the REMAINING ticks. `WDT_WIN` = kick is
  accepted while remaining <= WIN. New timeout values apply at the next kick / alive / enable.

## Portability / physical-design notes
* No `initial` blocks, `$clog2`, SystemVerilog, memories, tri-states or clock gating in RTL.
* All async resets are active-low and asserted/released the same way as the other IPs.
* Reset state is safe: DISARMED, `motor_en_o = 0`, no action.
* Only two clocks-domain-crossing points: the optional `nexa_cdc_sync` on level inputs
  (`IN_SYNC >= 2`) — in ASIC replace the body of `nexa_cdc_sync` by the library synchroniser.
  `alive_i` must be a synchronous pulse.
* `por_n` is used only by the reset-cause flops. Single-reset systems tie `por_n = rst_n`.
* `wdt_rst_req_o` must go to the SoC reset controller (synchronise + stretch),
  never straight into this block's `rst_n`.
* Constant-reset flops of unused bits are removed by synthesis; all widths scale with parameters.
* Compare operators are `>=` so a timeout lowered below the running count still fires.

## Integration (nothing in the existing project is modified)
This IP compiles and simulates on its own: its only project dependencies are
`nexa_apb_regif` and `nexa_cdc_sync` (read-only, listed in `nexa_failsafe.f`).
Its APB ports are identical to `nexa_apb_timer` (12-bit `paddr`, 32-bit data,
`pstrb`, one-hot `psel`), and slot 19 is already reserved and exported by
`nexa_soc_min` (`apb_psel_o` ...), so it can also sit in the board top without
touching the SoC. The only existing line to change later is the `SLOT_EN` term
in `nexa_addr_map.vh`. `tb/tb_nexa_failsafe_bus.v` proves the fit using the real
`nexa_apb_mux` and `nexa_apb_timer`.

Optional steps for a later merge:
1. `ip/nexa_common/rtl/nexa_addr_map.vh`: add to `NEXA_APB_SLOT_EN`
   `| (32'd1 << \`NEXA_APB_FAILSAFE)` and move the `FAILSAFE` line out of the
   "no RTL yet" comment.
2. `soc/nexa_soc.f`: add `-f ip/nexa_failsafe/nexa_failsafe.f`.
3. `soc/rtl/nexa_soc_min.v`, same pattern as the timer:
```verilog
localparam [NUM_SLOTS-1:0]    FS_SEL = {{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_FAILSAFE;
localparam [NUM_SLOTS*32-1:0] FS_DAT = {{(NUM_SLOTS*32-32){1'b0}}, 32'hFFFF_FFFF} << (`NEXA_APB_FAILSAFE*32);
// add FS_SEL to INT_SEL and FS_DAT to INT_DAT

wire [31:0] fs_prdata; wire fs_pready, fs_pslverr, fs_irq, fs_armed, fs_motor_en;
wire [1:0]  fs_action; wire fs_active, fs_kill, fs_wdt_rst;

nexa_apb_failsafe #(.NUM_HB(3), .NUM_FLT(4), .NUM_PREARM(4)) u_failsafe (   // add TICK_EXT/HAS_* to slim it
    .clk(clk), .rst_n(rst_n), .por_n(por_n),            // por_n = rst_n if single reset
    .psel(apb_psel[`NEXA_APB_FAILSAFE]), .penable(apb_penable), .pwrite(apb_pwrite),
    .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
    .prdata(fs_prdata), .pready(fs_pready), .pslverr(fs_pslverr),
    .alive_i(fs_alive), .flt_i(fs_flt), .prearm_i(fs_prearm),
    .rc_arm_i(rc_arm), .thr_low_i(thr_low),
    .wdt_halt_i(1'b0), .wdt_kick_i(1'b0),
    .tick_i(1'b0), .tick_o(),                            // or timer tc_o[0] with TICK_EXT = 1
    .armed_o(fs_armed), .motor_en_o(fs_motor_en), .arm_state_o(),
    .fs_action_o(fs_action), .fs_active_o(fs_active), .fs_kill_o(fs_kill),
    .wdt_rst_req_o(fs_wdt_rst), .irq_o(fs_irq)
);
// then OR the pready / pslverr / prdata terms like timer_*, and:
//  - irq: add fs_irq to PLIC source 10 (plic_srcs[10]) or PicoRV32 irq_v
//  - motor_en_o -> Mixer / PWM enable, fs_action_o -> Position block
//  - fs_wdt_rst -> reset controller
```
(`apb_paddr` / `apb_pwdata` / `apb_pstrb` are the names used for the timer instance;
copy the exact signal names from `u_timer` in `nexa_soc_min.v`.)

## Run the simulation (QuestaSim, with waveform)
```
cd ip/nexa_failsafe/sim
./run_sim.sh          # unit testbench  -> tb_nexa_failsafe
./run_sim.sh bus      # bus testbench   -> tb_nexa_failsafe_bus (real apb mux + timer)
```
or `vsim -do run_sim.do` / `vsim -do run_sim_bus.do` from the `sim/` folder. The scripts
find `nexa_apb_regif.v`, `nexa_cdc_sync.v` (and for `bus`: `nexa_apb_mux.v`, the timer,
`nexa_addr_map.vh`) anywhere under `ip/`, the same way as `nexa_timer/sim/run_sim.do`.
Look for `TB RESULT: PASS` in the Transcript.
