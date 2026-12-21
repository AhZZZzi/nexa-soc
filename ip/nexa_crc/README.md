# nexa_crc: bộ tính CRC lập trình được (APB slot 20, 0x4001_4000)

Khối CRC dùng chung cho SoC UAV: kiểm tra khung MAVLink / CRSF / MSP, ADS-B, kiểm tra toàn vẹn ảnh firmware trên flash.
Một khối phục vụ mọi chuẩn nhờ **mô hình Rocksoft** đầy đủ: độ rộng 8 / 16 / 24 / 32 bit, đa thức, giá trị khởi tạo,
đảo bit vào, đảo bit ra, XOR cuối. Mặc định sau reset là **CRC-32 (Ethernet / zlib)**, nên dùng được ngay không cần cấu hình.

Phiên bản: **1.0**. QuestaSim 2025.2: `TB RESULT: PASS (389 checks)`, 11 nhóm test, 0 lỗi. Verilator: 0 lỗi (còn 1 cảnh báo
SYNCASYNCNET nằm ở `nexa_sync_fifo.v` dùng chung). Thuật toán còn được kiểm bằng mô hình Python, xem mục 8.

## 1. Kiến trúc
```
 APB ── nexa_apb_regif ── thanh ghi CFG / POLY / INIT / XOROUT / STATUS
              │ ghi DATA (cỡ theo PSTRB) hoặc CTRL.INIT
              ▼
        nexa_sync_fifo   hàng đợi lệnh {INIT | DATA 1..4 byte}, giữ đúng thứ tự chương trình
              │
              ▼
        nexa_crc_eng     thanh ghi CRC 32 bit CĂN TRÁI, UNROLL bit mỗi clock, phản hồi luôn ở bit 31
              │
        nexa_crc_align   mọi thứ phụ thuộc độ rộng: căn trái POLY/INIT, căn phải/đảo/XOR/mask kết quả
```
- **Căn trái**: CRC rộng W bit nằm ở bit [31:32-W], phản hồi luôn là bit 31 nên một đường dữ liệu phục vụ cả 4 độ rộng.
  Đảo bit cả từ 32 bit căn trái cho ra ngay giá trị W bit đã đảo và căn phải, không cần dịch.
- **Không có barrel shifter**: chỉ mux 4:1 (độ rộng là bội của 8).
- **Một clock**, reset async mức thấp như toàn dự án, không latch, không clock phụ.

## 2. Tham số
| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `FIFO_AW` | 1 | độ sâu hàng đợi = 2^FIFO_AW lệnh (1..6); mặc định 2 lệnh |
| `UNROLL` | 4 | số bit xử lý mỗi clock: 1, 2, 4 hoặc 8 |

`UNROLL` đổi diện tích lấy tốc độ: đường tổ hợp dài = UNROLL tầng XOR, diện tích khoảng UNROLL x 32 cổng AND/XOR.
Thông lượng ghi từ 32 bit (tính theo số clock của mô hình, 50 MHz, gồm 1 clock nạp mỗi từ):

| UNROLL | Clock cho một từ 32 bit | Thông lượng |
|---|---|---|
| 1 | 33 | khoảng 48 Mbit/s |
| 2 | 17 | khoảng 94 Mbit/s |
| 4 (mặc định) | 9 | khoảng 178 Mbit/s |
| 8 | 5 | khoảng 320 Mbit/s |

**Vì sao mặc định nhỏ**: hàng đợi lệnh là phần lớn nhất của khối (mỗi mục 35 bit). Một lệnh store APB của CPU mất nhiều clock hơn
thời gian engine xử lý một từ (9 clock ở `UNROLL=4`), nên 2 mục đủ để giữ thứ tự INIT/DATA; luồng dữ liệu của UAV (MAVLink 57600 baud,
CRSF, kiểm tra flash) cần xa dưới 48 Mbit/s. Tăng `FIFO_AW`/`UNROLL` chỉ khi có bên ghi dồn dập (DMA).
Ước tính tay (chưa synthesis) ở mặc định: khoảng 280 flop, so với khoảng 355 flop với `FIFO_AW=2, UNROLL=8`; thanh ghi dịch dữ liệu
(32 flop) không có reset.

## 3. Chân
`clk`, `rst_n`, bus APB (`psel penable pwrite paddr[11:0] pwdata pstrb` vào; `prdata pready pslverr` ra). Không có chân khác.

## 4. Bản đồ thanh ghi (offset từ 0x4001_4000)
Ghi theo byte-strobe được cho CFG, POLY, INIT, XOROUT (các byte không được ghi giữ nguyên). Địa chỉ không có hoặc không căn lề,
và ghi vào thanh ghi chỉ đọc, đều trả `PSLVERR`. Không có wait state.

| Offset | Tên | Truy cập | Bit | Reset |
|---|---|---|---|---|
| 0x000 | CFG | RW | [1:0] WSEL (độ rộng = 8 x (WSEL+1)), [2] REFIN, [3] REFOUT | 0xF |
| 0x004 | POLY | RW | đa thức dạng thường (không đảo), căn phải | 0x04C11DB7 |
| 0x008 | INIT | RW | giá trị khởi tạo, căn phải | 0xFFFFFFFF |
| 0x00C | XOROUT | RW | XOR cuối, căn phải | 0xFFFFFFFF |
| 0x010 | DATA | W / R | ghi: nạp dữ liệu, cỡ theo PSTRB (xem dưới); đọc: giống RESULT | |
| 0x014 | RESULT | RO | CRC sau đảo ra / XOR / mask độ rộng | |
| 0x018 | CTRL | W | [0] INIT: xếp vào hàng đợi lệnh "nạp giá trị khởi tạo" (đọc về 0) | |
| 0x01C | STATUS | RO / W1C | RO: [0] BUSY, [1] EMPTY, [2] FULL. W1C: [8] OVR, [9] CFGERR, [10] BADSTRB | 0x2 |
| 0x020 | FSTAT | RO | [FIFO_AW:0] số lệnh trong hàng đợi | 0 |
| 0xF00 | ID | RO | [31:16] = 0x4352 ('CR'), [15:8] = 32, [7:0] = 1 | |
| 0xF04 | CAP | RO | [7:0] FIFO_AW, [15:8] UNROLL | |

**Cỡ dữ liệu theo PSTRB** (cách một lệnh `sb` / `sh` / `sw` tự chọn cỡ): `0001` = 1 byte, `0011` = 2 byte, `0111` = 3 byte,
`1111` = 4 byte. Byte 0 (bit [7:0]) được xử lý trước (thứ tự little-endian của bộ nhớ). PSTRB khác đi bị bỏ qua và set `BADSTRB`.
Dữ liệu big-endian trong thanh ghi 32 bit cần đảo byte trước.

## 5. Hoạt động
- **Trình tự dùng**: cấu hình một lần; mỗi thông điệp: `CTRL = INIT`, ghi `DATA` (trộn cỡ tuỳ ý), chờ `STATUS.BUSY = 0`, đọc `RESULT`.
- **Thứ tự**: INIT và DATA cùng đi qua hàng đợi nên luôn được thực hiện đúng thứ tự ghi; có thể ghi INIT ngay sau dữ liệu của
  thông điệp trước mà không cần chờ.
- **Hàng đợi đầy**: lệnh mới bị bỏ và set `OVR` (nên dùng `STATUS.FULL` làm điều khiển luồng, hoặc `UNROLL = 8` thì CPU không bao giờ ghi nhanh hơn engine).
- **Khoá cấu hình**: CFG, POLY, INIT, XOROUT chỉ ghi được khi `BUSY = 0`; ghi khi bận bị bỏ qua và set `CFGERR`.
- **RESULT** hợp lệ khi `BUSY = 0`; khi đang xử lý nó hiện giá trị đang chạy.
- Bit của POLY / INIT / XOROUT phía trên độ rộng bị bỏ qua.
- Tên chuẩn đi kèm kiểm tra: CRC-32 (ISO-HDLC, MPEG-2, C), CRC-16 (ARC, CCITT-FALSE, XMODEM, KERMIT, MCRF4XX, X-25, MODBUS),
  CRC-8 (SMBUS, DVB-S2, MAXIM), CRC-24 (OPENPGP, BLE).

## 6. Hướng dẫn lập trình
Xem `nexa_crc_map_snippet.h` (macro thanh ghi và 3 ví dụ: CRC-32 của bộ đệm, MAVLink CRC-16/MCRF4XX, CRSF/MSP CRC-8 0xD5).

## 7. Layout / timing / portable
- Chỉ Verilog-2001, không primitive hãng; mảng nhớ nằm trong `nexa_sync_fifo` dùng chung (35 bit x 2^FIFO_AW).
- Đường tổ hợp dài nhất là `UNROLL` tầng XOR; hạ `UNROLL` nếu cần clock cao hơn. Các thanh ghi cấu hình bị khoá khi bận nên
  đường từ chúng vào engine gần như tĩnh (vẫn single-cycle, không cần multicycle).
- Hai SDC mẫu trong `constraints/` (ASIC và Quartus). Bộ chạy Quartus riêng cho khối trong `quartus/`:
  `quartus\run_fmax.bat base` hoặc `run_fmax.bat p5 "PERIOD=5"` (giống khối ADC).
- `scripts/lint.sh nexa_apb_crc ip/nexa_crc/nexa_crc.f` và `scripts/synth_check.sh nexa_apb_crc ip/nexa_crc/nexa_crc.f`.

### Số đo Quartus (25.1 Lite, Cyclone V 5CSXFC6D6F31C6, cấu hình mặc định `FIFO_AW=1`, `UNROLL=4`, đường tải tay không tính I/O)
| Mục | Giá trị |
|---|---|
| Logic | **403 ALM** (dưới 1% của 41.910) |
| Thanh ghi | 291 (đã gồm logic bypass Quartus thêm quanh RAM của FIFO; trên ASIC FIFO là flop, ước tính khoảng 280 flop tổng) |
| Block memory | 70 bit (hàng đợi 35 bit x 2 mục, 1 RAM block), 0 DSP, 0 PLL |
| **Fmax** (ép `PERIOD=4`) | **217,3 MHz** (Slow 85C), 216,6 MHz (Slow 0C). Ở 4 ns (250 MHz) setup âm -0,602 ns là đúng kỳ vọng vì yêu cầu cao hơn mức đạt được; đường dài nhất khoảng 4,6 ns |
| Setup / hold khi chạy chặt vừa đủ | setup +0,229 ns, hold nhỏ nhất +0,155 ns, cả 12 điều kiện PVT đều dương |
| Dư so với SoC 50 MHz | khoảng 4,3 lần |
Bộ fit chỉ tối ưu đến khi vừa đạt chu kỳ yêu cầu, nên Fmax lấy từ lần chạy ép vượt khả năng (setup âm) mới là giới hạn thật.
Số cell Yosys mức word (`synth_check.sh`): 159 cell, trong đó thanh ghi dịch `sh_q` là `$dff` không reset (đúng thiết kế), hàng đợi là một `$mem`.
Để so sánh diện tích mức gate giữa các giá trị `UNROLL` / `FIFO_AW`: `ip/nexa_crc/scripts/yosys_gates.sh nexa_apb_crc ip/nexa_crc/nexa_crc.f UNROLL=8`.

## 8. Kiểm chứng
| Thành phần | Nội dung |
|---|---|
| `model/crc_golden.py` | mô hình chuẩn Rocksoft đã khớp 15 giá trị kiểm tra chuẩn và `zlib`; mô hình theo cấu trúc phần cứng (căn trái, UNROLL bit/clock) khớp mô hình chuẩn trên hàng nghìn ca ngẫu nhiên |
| `tb/tb_nexa_crc.v` | tự kiểm tra, 4 DUT (UNROLL 8/1/4/2, hàng đợi 4/2/8/4 (đều đặt tường minh, không phụ thuộc mặc định)), 11 nhóm test: giá trị reset, CRC-32 từ reset, bảng 15 thuật toán chuẩn với mọi kiểu ghi, ngẫu nhiên so với mô hình tham chiếu viết ngay trong TB, thứ tự INIT, tràn hàng đợi, khoá cấu hình, PSTRB sai, PSLVERR, thời gian bận = 32/UNROLL clock, DATA đọc = RESULT; cuối bài cộng bộ đếm assertion |
| assertion trong RTL | chỉ chạy khi mô phỏng (`ifndef SYNTHESIS`): số bit còn lại là bội của UNROLL và không quá 32, độ sâu hàng đợi, cấu hình không đổi khi bận |

Chạy: `cd sim && ./run_sim.sh`, tìm `TB RESULT: PASS`.

## 9. Ghép vào SoC (để sau)
`rtl/nexa_crc_slot.v` nhận bus APB như SoC xuất ra và trả `pready/pslverr/prdata` đã đặt đúng slot 20, chỉ cần OR vào các vector
`ext_*` hiện có. Khi ghép thật cần thêm `NEXA_APB_CRC` vào `NEXA_APB_SLOT_EN` (nếu không mux cắt slot). Không sửa file gốc nào trong gói này.

## 10. Danh sách file
`rtl/` (eng, align, apb_crc, slot) · `tb/` · `sim/` · `model/` · `constraints/` · `quartus/` · `scripts/` · `nexa_crc.f` · `nexa_crc_map_snippet.h`
