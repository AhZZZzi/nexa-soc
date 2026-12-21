# nexa_flash — SPI Flash & SD-Card Controller IP

Portable, ASIC/OpenLane-friendly APB SPI Flash / SD-card master controller for **NEXA-SoC** (`NEXA_APB_FLASH`, slot 13, `0x4000_D000`).

## Architecture
- `nexa_flash_core` ([rtl/nexa_flash_core.v](rtl/nexa_flash_core.v)): wraps `nexa_spi_master` (`div >= 2` for 2-FF `miso_i` synchroniser) + TX (`12-bit x 2^FIFO_AW`) and RX (`8-bit x 2^FIFO_AW`) `nexa_sync_fifo` buffers, multi-CS selector (`NUM_CS`, e.g. `CS0` = SPI NOR Flash, `CS1` = SD card over SPI), single-command burst reads (`1..256` bytes with lossless pause when RX FIFO is full), optional full-duplex capture, and registered glitch-free output pins (`sck_o`, `mosi_o`, `cs_n_o`).
- `nexa_apb_flash` ([rtl/nexa_apb_flash.v](rtl/nexa_apb_flash.v)): APB slave via `nexa_apb_regif` with byte strobes, `PSLVERR`, programmable RX/TX thresholds, W1C sticky flags, and registered PLIC `irq_o`.
- `nexa_flash_slot` ([rtl/nexa_flash_slot.v](rtl/nexa_flash_slot.v)): slot template wrapper.

## Parameters
| Parameter | Default | Range | Description |
|---|---:|---|---|
| `CLK_HZ` | `50_000_000` | `> 0` | System clock frequency (derives `DIV_RST` targeting <= 10 MHz) |
| `FIFO_AW` | `2` | `2..6` | TX/RX FIFO depth = `2^FIFO_AW` (default 4 entries) |
| `NUM_CS` | `2` | `1..4` | Number of active-low chip selects (`CS0` Flash, `CS1` SD card) |
| `HAS_LOOP` | `1` | `0..1` | `1` = internal MOSI->MISO loopback mode (masks external pins) |

## Verification
```sh
bash ip/nexa_flash/sim/run_sim.sh --iverilog
vsim -c -do "do ip/nexa_flash/sim/run_sim.do; exit"
```
