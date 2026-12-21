# nexa_debug: Cầu Debug UART → AXI4 Master

Khối **Debug Bridge phần cứng** thay thế JTAG cho NEXA-SoC (dùng PicoRV32), cho phép máy tính ngoài đọc/ghi trực tiếp toàn bộ bản đồ bộ nhớ AXI/APB, nạp nhanh SRAM, theo dõi `trap`/`bus_err` và giữ/nhả reset CPU chỉ qua 2 chân `rxd_i`/`txd_o`.

## 1. Kiến trúc
```
  rxd_i ─► nexa_cdc_sync ─► UART 8N1 RX ─► Protocol FSM ─► AXI4 Master (AW/W/B, AR/R)
  txd_o ◄────────────────── UART 8N1 TX ◄── Holding Reg ◄─────────────────────────────
                                                └──► cpu_halt_req_o / sys_rst_req_o
```

- Không dùng bộ đệm FIFO/SRAM nội bộ: đọc block truyền thẳng từng từ qua UART TX (tận dụng backpressure `m_rready`), ghi block phát giao dịch đơn cho từng từ để không khóa crossbar khi đợi byte UART.
- Hỗ trợ tự cắt burst đọc tại ranh giới 4 KB theo chuẩn AXI4.

## 2. Tham số
| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `ID_W` / `ADDR_W` / `DATA_W` | `4` / `32` / `32` | Độ rộng bus AXI4 |
| `CLK_HZ` / `BAUD_HZ` | `50_000_000` / `115_200` | Tính bộ chia baud mặc định `(CLK_HZ/BAUD_HZ)-1` |
| `BIT_DIV_RST` | `0` | Nếu `> 0`, ghi đè bộ chia baud reset (dùng khi mô phỏng nhanh) |
| `HAS_BURST` | `1` | `1` = bật lệnh `OP_RDBLK` (`0x04`) và `OP_WRBLK` (`0x05`) |
| `MAX_BURST` | `64` | Số word tối đa mỗi lệnh block (`1..256`) |
| `HAS_CPU_CTRL` | `1` | `1` = bật lệnh `OP_CPU_CTL` (`0x06`) điều khiển `cpu_halt_req_o` / `sys_rst_req_o` |
| `HAS_COUNTERS` | `1` | `1` = bật bộ đếm 16-bit `RD_CNT`/`WR_CNT` trong `STATUS` (`0` giảm 32 FF) |

## 3. Giao thức gói UART (8N1, LSB-first, `SOF = 0x55`)
| Mã lệnh | Tên | Khung gửi (PC → SoC) | Khung trả (SoC → PC) |
|---|---|---|---|
| `0x01` | `PING` | `[55 01]` | `[AA 00 VER CAPS 'N' 'D' 'B' 'G']` |
| `0x02` | `RD32` | `[55 02 A0..A3]` | `[AA RESP D0..D3]` |
| `0x03` | `WR32` | `[55 03 STRB A0..A3 D0..D3]` | `[AA RESP]` |
| `0x04` | `RDBLK` | `[55 04 LEN_M1 A0..A3]` | `[AA LEN_USED D0..Dn RESP_OR]` |
| `0x05` | `WRBLK` | `[55 05 LEN_M1 A0..A3 D0..Dn]` | `[AA RESP_OR]` |
| `0x06` | `CPU_CTL` | `[55 06 VAL]` (`[0]` halt, `[1]` sys_rst, `[2]` clr_err) | `[AA STATUS]` |
| `0x07` | `CFG_BAUD` | `[55 07 DIV_L DIV_H]` | `[AA 00]` (đổi baud sau khi gửi ACK) |
| `0x08` | `STATUS` | `[55 08]` | `[AA STATUS RD_L RD_H WR_L WR_H]` |
| khác | Invalid | `[55 OP ...]` | `[EE OP]` |

## 4. Mô phỏng & kiểm chứng
```bash
./ip/nexa_debug/sim/run_sim.sh            # QuestaSim GUI + waveform
./ip/nexa_debug/sim/run_sim.sh --batch    # QuestaSim console
./ip/nexa_debug/sim/run_sim.sh --iverilog # Icarus Verilog console
python3 ip/nexa_debug/sim/nexa_debug_check.py mutate
```
