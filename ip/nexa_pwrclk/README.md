# nexa_pwrclk — Portable Power, Clock & Reset Controller

`nexa_apb_pwrclk` là khối quản lý **nguồn (Power Domains), xung nhịp (PLL + Clock Gating) và Reset** của NEXA-SoC trên bus APB (slot `23` — `0x4001_7000`).

## Kiến trúc & Khả năng mở rộng / ASIC Layout
- **Độc lập công nghệ chip (Chip-independent)**: chuẩn IEEE 1364-2001 Verilog, không phụ thuộc cell PLL/ICG của riêng hãng FPGA/ASIC nào.
- **Clock Gating an toàn (`nexa_icg`)**:
  - `HAS_ICG = 0` (mặc định trên FPGA/RTL đơn giản): bypass thẳng `sys_clk_o`, không sinh clock nhánh nên giữ STA đơn giản tuyệt đối; vẫn xuất vector `clk_en_o` + `wake_en_i`.
  - `HAS_ICG = 1` (ASIC / OpenLane): dùng ICG latch mức thấp chống glitch kèm `scan_en_q` cho DFT; dễ dàng thay `nexa_icg.v` bằng cell PDK (`sky130_fd_sc_hd__dlclkp`, `gf180mcu_*__icgtp`) giống mô hình `nexa_ram_sdp`.
- **Glitch-free Clock Mux & PLL Guard (`nexa_clk_mux2`)**:
  - `HAS_PLL = 1`: ranh giới PLL trung lập (`pll_en_o`, `pll_bypass_o`, `pll_cfg_o`, đồng bộ 2-FF `pll_lock_i`, phát hiện mất khóa `PLL_LOL`).
  - `HAS_CLK_MUX = 1`: bộ chọn 2:1 đồng bộ hai sườn chống runt pulse; chỉ chuyển sang `pll_clk_i` khi PLL đã khóa.
- **Power Sequencer (`nexa_pwr_seq`)**: điều khiển tuần tự tắt/bật tối đa `NUM_PD = 4` miền nguồn (`NPU`, `VISION`, `CAM0`, `CAM1`) theo đúng thứ tự UPF:
  - Tắt nguồn: `ISO = 1` → `RET = 1` (tùy chọn) → `PWR_SW = 0` → chờ `PWR_ACK = 0`.
  - Bật nguồn: `PWR_SW = 1` → chờ `PWR_ACK = 1` → `RET = 0` → `ISO = 0`.
- **Reset Controller**: ghi nhận nguyên nhân reset (`POR`, `WDT`, `SW`, `DBG`, `PLL_LOL` — tồn tại qua soft/WDT reset), phát xung `SW_RST` theo khóa an toàn `0xA55A_0001`, và reset mềm từng phân hệ qua `SUB_RST`.

## Bản đồ thanh ghi (Offset từ `0x4001_7000`)

| Offset | Tên | R/W | Mô tả |
|---|---|---|---|
| `0x000` | `CTRL` | RW | `[0] PLL_EN`, `[1] PLL_BYPASS`, `[2] CLK_SEL`, `[3] SLEEP_REQ`, `[4] SCAN_TEST_EN`, `[5] WDT_RST_EN` |
| `0x004` | `STATUS` | RO | `[0] PLL_LOCK_RAW`, `[1] PLL_LOCKED`, `[2] CLK_ACT_PLL`, `[3] PWR_BUSY`, `[7:4] PD_ON`, `[11:8] PD_ISO`, `[15:12] PD_RET`, `[16] SLEEP` |
| `0x008` | `CLK_EN` | RW | `[15:0]` bật/tắt xung từng khối (`0:NPU 1:VIS 2:ISP 3:CAM0 4:CAM1 5:DMA 6:SDRAM 7:I2C 8:ADC 9:CRC 10:UART 11:IMU 12:FLIGHT 13:RC 14:DBG`) |
| `0x00C` | `CLK_STAT` | RO | `[15:0]` trạng thái thực tế (`CLK_EN | wake_en_i`) |
| `0x010` | `PLL_CFG` | RW | `[31:0]` cấu hình bộ chia/nhân PLL |
| `0x014` | `PWR_CTRL` | RW | `[3:0] PD_REQ` (1=ON, 0=OFF), `[19:16] PD_RET_EN` |
| `0x018` | `PWR_DLY` | RW | `[7:0] SEQ_DLY` (chu kỳ chờ mỗi bước ISO/RET/SW, reset=4) |
| `0x01C` | `RST_CTRL` | W | Ghi `0xA55A_0001` để phát xung `SW_RST` (đọc = 0) |
| `0x020` | `RST_CAUSE` | W1C | `[0] POR`, `[1] WDT`, `[2] SW`, `[3] DBG`, `[4] PLL_LOL` |
| `0x024` | `SUB_RST` | RW | `[15:0]` reset mềm từng phân hệ (active-high, xuất ra `sub_rst_n_o`) |
| `0x028` | `IRQ_EN` | RW | `[0] PLL_LOCK`, `[1] PLL_LOL`, `[2] PWR_DONE`, `[3] WAKE` |
| `0x02C` | `IRQ_STAT` | W1C | `[3:0]` cờ ngắt sticky |
| `0x030` | `IRQ_MASKED` | RO | `IRQ_STAT & IRQ_EN` |
| `0xF00` | `ID` | RO | `0x5043_0101` (`"PC"` v1.1) |
| `0xF04` | `CAP` | RO | `[7:0] NUM_CLK`, `[15:8] NUM_PD`, `[16] HAS_ICG`, `[17] HAS_CLK_MUX`, `[18] HAS_PLL`, `[19] HAS_PWR_SEQ`, `[20] HAS_SUB_RST` |
