# nexa_i2c — Portable APB I2C Master Controller

`nexa_apb_i2c` là khối giao tiếp **I2C Master** gắn trên bus APB (slot `21` — `0x4001_5000`) của NEXA-SoC, dùng để đọc/ghi các cảm biến tốc độ trung bình/chậm trên UAV như **barometer** (BMP280/MS5611), **magnetometer** (QMC5883L/HMC5883L), **ToF lidar** (VL53L0X/VL53L1X) và EEPROM cấu hình.

## Đặc tính thiết kế & Khả năng mở rộng / ASIC Layout
- **Hoàn toàn độc lập chip (Chip-independent)**: chuẩn IEEE 1364-2001 Verilog, **không có tri-state nội bộ (`inout`)** — dùng cặp chân tách `scl_oe_o / scl_i` và `sda_oe_o / sda_i` (active-high OE kéo đường dây xuống mức thấp), ánh xạ trực tiếp sang cell I/O open-drain của mọi PDK ASIC (OpenLane/SKY130/GF180) và mọi FPGA (Intel, Xilinx, Lattice).
- **An toàn miền clock & nhiễu**: đầu ra `scl_oe_o`, `sda_oe_o` xuất thẳng từ Flip-Flop (không glitch); đầu vào `scl_i`, `sda_i` qua bộ đồng bộ 2 tầng FF (`div_eff` tự động kẹp $\ge 3$ ở phần cứng); hỗ trợ **clock stretching** từ slave.
- **Tái sử dụng module chuẩn dự án**: sử dụng `nexa_apb_regif`, `nexa_sync_fifo`, và `nexa_i2c_master`.
- **Cấu hình hóa bằng tham số**:
  - `CLK_HZ` (mặc định `50_000_000`): tự tính `DIV_RST` cho tốc độ Fast-mode 400 kHz.
  - `FIFO_AW` (`2..6`, mặc định `3` = 8 phần tử cho TX & RX FIFO).
  - `HAS_TMO` (`1`/`0`): bật/tắt bộ giám sát timeout khi slave kéo SCL quá lâu.
  - `HAS_LOOP` (`1`/`0`): bật/tắt chế độ loopback số nội bộ (giữ chân ngoài ở trạng thái thả nổi).

## Bản đồ thanh ghi (Offset từ `0x4001_5000`)

| Offset | Tên | R/W | Mô tả |
|---|---|---|---|
| `0x000` | `CTRL` | RW/W1P | `[0] EN`, `[1] AUTO_STOP_NACK` (reset=1), `[2] LOOP`, W1P: `[3] BUS_REC` (9 xung SCL + STOP), `[4] FLUSH_TX`, `[5] FLUSH_RX` |
| `0x004` | `STATUS` | RO/W1C | `[0] BUSY`, `[1] BUS_ACTIVE`, `[2] TX_EMPTY`, `[3] TX_FULL`, `[4] RX_EMPTY`, `[5] RX_FULL`, `[6] SCL_LINE`, `[7] SDA_LINE`, W1C: `[8] DONE`, `[9] NACK_ERR`, `[10] TMO_ERR`, `[11] TX_OVR`, `[12] RX_OVR`, RO: `[13] TX_DONE_LVL` |
| `0x008` | `IRQ_EN` | RW | `[0] DONE`, `[1] NACK_ERR`, `[2] TMO_ERR`, `[3] RX_THR`, `[4] TX_THR`, `[5] TX_OVR`, `[6] RX_OVR` |
| `0x00C` | `IRQ_MASKED` | RO | `raw_irq & IRQ_EN` |
| `0x010` | `CMD_DATA` | W / R | **W**: push lệnh `{NACK[11], STOP[10], START[9], RD[8], DATA[7:0]}` (khi `RD=1`, `DATA[7:0]` = số byte đọc `- 1`, đọc tối đa 256 byte chỉ với 1 lệnh và tự kéo SCL chờ khi RX FIFO đầy). **R**: pop RX FIFO (`[7:0] DATA`, `[31] RX_EMPTY`) |
| `0x014` | `RX_PEEK` | RO | Đọc `[7:0]` byte đầu RX FIFO không pop (`[31] RX_EMPTY`) |
| `0x018` | `CLK_DIV` | RW | `[15:0] DIV`: $f_{SCL} = f_{clk} / (4 \cdot (\max(\text{DIV}, 3) + 1))$ |
| `0x01C` | `TMO_CFG` | RW | `[15:0] TMO_LIMIT` theo đơn vị 256 chu kỳ `clk` (`0` = tắt) |
| `0x020` | `FIFO_CTRL` | RW | `[7:0] RX_TRIG` (reset=1), `[15:8] TX_TRIG` (reset=0) |
| `0x024` | `FIFO_LVL` | RO | `[7:0] TX_CNT`, `[15:8] RX_CNT` |
| `0xF00` | `ID` | RO | `0x4932_0101` (`"I2"` v1.1) |
| `0xF04` | `CAP` | RO | `[7:0] FIFO_AW`, `[8] HAS_TMO`, `[9] HAS_LOOP`, `[31:16] DIV_RST` |

## Kiểm tra nhanh
- Lint / Yosys:
  - `./scripts/lint.sh nexa_apb_i2c ip/nexa_i2c/nexa_i2c.f`
  - `./scripts/synth_check.sh nexa_apb_i2c ip/nexa_i2c/nexa_i2c.f`
- Mô phỏng:
  - QuestaSim: chạy `do run_sim.do` trong `ip/nexa_i2c/sim` (hoặc `./ip/nexa_i2c/sim/run_sim.sh`)
  - Icarus Verilog: `./ip/nexa_i2c/sim/run_sim.sh --iverilog`
