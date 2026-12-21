# nexa_loopsync — Control-Loop Sync & DRDY Trigger IP

Portable, OpenLane-ready APB control-loop synchroniser and DRDY trigger coordinator for **NEXA-SoC** (`NEXA_APB_LOOPSYNC`, slot 18, `0x4001_2000`).

## Architecture
- `nexa_loopsync_core` ([rtl/nexa_loopsync_core.v](rtl/nexa_loopsync_core.v)): 2-FF synchronises `drdy_i`, supports rising/falling polarity, programmable deglitch holdoff window, internal down-counter period timer, external-to-timer automatic failover, `1:(SUB_DIV+1)` sub-divided outer-loop trigger `sub_trig_o`, registered glitch-free trigger outputs (`loop_trig_o`, `sub_trig_o`), and non-reset profiler counters (`LOOP_CNT`, `LAST_LAT`, `MAX_LAT`, `OVR_CNT`) cleared synchronously via `CLR_STATS`.
- `nexa_apb_loopsync` ([rtl/nexa_apb_loopsync.v](rtl/nexa_apb_loopsync.v)): APB slave via `nexa_apb_regif` with byte strobes, `PSLVERR`, sticky W1C events, and registered PLIC `irq_o`.
- `nexa_loopsync_slot` ([rtl/nexa_loopsync_slot.v](rtl/nexa_loopsync_slot.v)): slot wrapper template.

## Parameters
| Parameter | Default | Range | Description |
|---|---:|---|---|
| `CLK_HZ` | `50_000_000` | `> 0` | System clock frequency (derives 1 kHz `PER_RST`) |
| `NUM_SRC` | `2` | `1..4` | Number of DRDY input channels |
| `CNT_W` | `20` | `8..24` | Period & timeout counter width in bits |
| `LAT_W` | `16` | `8..16` | Latency counter width in bits |
| `HAS_PROF` | `1` | `0..1` | Enable latency / overrun profiler |
| `HAS_SUB_DIV` | `1` | `0..1` | Enable `1:(SUB_DIV+1)` sub-trigger divider |
| `HAS_LOOP` | `1` | `0..1` | Enable internal trigger-to-done loopback self-test |

## Verification
```sh
bash ip/nexa_loopsync/sim/run_sim.sh --iverilog
vsim -c -do "do ip/nexa_loopsync/sim/run_sim.do; exit"
```
