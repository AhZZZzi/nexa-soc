# nexa_rc : RC input (SBUS / PPM) cho NEXA-SoC

Khối nhận lệnh điều khiển từ tay RC: **một chân vào**, giải mã **SBUS** (100 kbaud, 8E2, đảo mức) hoặc
**PPM-sum**, đưa NCH kênh lên APB, và cấp sẵn cho `nexa_apb_failsafe` các tín hiệu nó cần
(xung alive, cần arm, ga thấp) mà không cần CPU. APB slot 14 (`NEXA_APB_RC`), base `0x4000_E000`.

> **Trạng thái kiểm chứng.** RTL và testbench được viết dựa trên `nexa_apb_regif`, `nexa_cdc_sync`, `nexa_apb_failsafe`
> thật trong `nexa_current.zip`. Môi trường viết code **không có simulator hay Quartus**, nên:
> testbench **chưa được chạy**, số flop bên dưới là **đếm tay** (chưa qua synthesis), và Fmax/slack **chưa đo**.
> Chạy `sim/run_sim.sh batch` (hoặc `iverilog`) trước, rồi `quartus/run_fmax.sh` để có số thật.

## 1. Cây file

```
ip/nexa_rc/
├── rtl/
│   ├── nexa_rc_tick.v    tick 1 us / 1 ms (bộ đếm xuống, không có bộ so sánh)
│   ├── nexa_rc_sbus.v    thu byte 8E2 + ghép frame SBUS
│   ├── nexa_rc_ppm.v     đo khoảng giữa hai cạnh PPM
│   ├── nexa_apb_rc.v     top: timer chung, buffer chung, thanh ghi, decode arm/ga, đầu ra
│   └── nexa_rc_slot.v    wrapper cắm vào 1 slot của bus APB 32 slot (giống nexa_crc_slot)
├── tb/tb_nexa_rc.v       testbench tự kiểm (3 cấu hình, in "TB RESULT: PASS/FAIL")
├── sim/                  run_sim.sh (gui | batch | iverilog), run_sim.do
├── constraints/          nexa_rc.sdc (ASIC), nexa_rc_fpga.sdc (Quartus)
├── quartus/              nexa_rc_fmax.tcl, run_fmax.sh/.bat
├── nexa_rc.f, nexa_rc_tb.f
├── nexa_rc_map_snippet.h dán vào soc/fw/common/nexa_map.h
└── README.md
```

Không sửa file nào của dự án gốc. `nexa_cdc_sync` và `nexa_apb_regif` dùng lại từ `nexa_common` / `nexa_bus`.

## 2. Chức năng và hành vi

- Giá trị kênh: SBUS = raw 11 bit (khoảng 172..1811, tâm 992). PPM = khoảng giữa hai cạnh lên, đơn vị us (khoảng 1000..2000).
- Frame chỉ được công bố khi hoàn chỉnh và hợp lệ, **tất cả kênh cùng lúc** (một xung clock). Phần mềm và `rc_data_o` không bao giờ thấy nửa frame cũ nửa frame mới.
- SBUS lỗi (parity, stop, header, end byte): bỏ cả frame, đếm 1 lỗi, rồi tự đồng bộ lại khi đường truyền im > 1 ms.
  Byte 0x0F nằm trong dữ liệu không bao giờ bị nhận nhầm là header.
- PPM: cạnh cách nhau < 200 us bị bỏ (lọc glitch). Cần ít nhất NCH kênh giữa hai khoảng sync, thừa thì bỏ, thiếu thì tính 1 lỗi.
- Trạng thái reset an toàn: `EN = 0`, `rc_valid_o = 0`, `rc_failsafe_o = 1`, arm = 0, thr_low = 0.
- `rc_arm_o` / `rc_thr_low_o` bằng 0 đến khi có frame tốt đầu tiên, rồi **giữ giá trị cuối khi mất link**
  (heartbeat của failsafe quyết định mất link nghĩa là gì; một glitch 30 ms không được làm disarm).
  Về 0 khi `EN = 0`.

### Cổng nối vào SoC

| Cổng | Ý nghĩa | Nối tới |
|---|---|---|
| `rc_in_i` | chân RC (bất đồng bộ) | pad |
| `tick_ms_i` | xung 1 ms đồng bộ (chỉ khi `MS_EXT=1`), không dùng thì nối 0 | `tc_o` của `nexa_apb_timer` |
| `rc_frame_o` | xung 1 clock mỗi frame tốt | `alive_i[<heartbeat RC>]` của failsafe |
| `rc_arm_o` | mức công tắc arm | `rc_arm_i` của failsafe |
| `rc_thr_low_o` | mức ga thấp | `thr_low_i` của failsafe |
| `rc_valid_o` | FRESH: có frame tốt trong TIMEOUT_MS gần nhất | tuỳ chọn (Mixer / Position) |
| `rc_failsafe_o` | không FRESH, hoặc receiver SBUS bật cờ failsafe | tuỳ chọn |
| `rc_data_o` | `{ch NCH-1 .. ch0}`, CH_W bit mỗi kênh | Mixer / Position |

`rc_data_o` không có reset (xem mục 5): **không xác định cho đến frame tốt đầu tiên**, hãy lọc bằng `rc_valid_o`.

## 3. Bản đồ thanh ghi (offset byte, 32 bit, căn lề từ)

| Offset | Tên | Truy cập | Nội dung |
|---|---|---|---|
| 0x000 | CTRL | RW | [0] EN, [1] MODE (0 SBUS, 1 PPM), [2] INV (reset 1), [3] CLR (ghi 1, đọc 0) |
| 0x004 | STATUS | RO / W1C | [0] FRESH, [1] FAILSAFE, [2] LOST, [3] CH17, [4] CH18, [5] NEW (W1C), [6] ERRSEEN (W1C), [7] ARM, [8] THR_LOW |
| 0x008 | FRAMES | RO | frame tốt, bão hòa, CNT_W bit |
| 0x00C | ERRORS | RO | frame lỗi, bão hòa |
| 0x010 | AGE_MS | RO | ms kể từ frame tốt gần nhất, bão hòa |
| 0x014 | TIMEOUT_MS | RW | ngưỡng mất link (reset 100) |
| 0x018 | BAUD_DIV | RW | clock mỗi bit SBUS (nếu `BAUD_REG=0` thì đọc ra hằng số, ghi bị bỏ) |
| 0x01C | SYNC_MIN_US | RW | ngưỡng khoảng sync PPM (reset 3000) |
| 0x020 | SW_CTRL | RW | [IW-1:0] ARM_CH, [4] ARM_INV, [8+IW-1:8] THR_CH, [12] THR_INV |
| 0x024 | ARM_TH | RW | `arm = (CH[ARM_CH] >= ARM_TH) ^ ARM_INV` |
| 0x028 | THR_TH | RW | `thr_low = (CH[THR_CH] < THR_TH) ^ THR_INV` |
| 0x040 + 4c | CH[c] | RO | kênh c (đọc 0 đến khi có frame tốt) |
| 0xF00 | CAP | RO | [7:0] NCH, [15:8] CH_W, [31:16] 0x5243 ("RC") (0 khi `RD16=1`) |
| 0xF04 | CAP2 | RO | [7:0] AGE_W, [15:8] CNT_W, [22:16] cờ tính năng (0 khi `RD16=1`, xem CAP3) |
| 0xF08 | VERSION | RO | 0x0001_0000 (`RD16=1`: 0x0000_0100) |
| 0xF0C | ID | RO | [15:0] 0x5243 ("RC"), luôn có |
| 0xF10 | CAP3 | RO | [6:0] SBUS, PPM, DIAG, SW, BAUD_REG, MS_EXT, APB_LIGHT; [7] RD16; [8] SYNC_REG; [10:9] PPM_SHIFT; [15:11] TH_W thực dùng |

- Đơn vị phụ thuộc núm: nếu `PPM_SHIFT = n` thì kênh PPM = (khoảng us) >> n. Nếu `TH_W < CH_W` thì `ARM_TH` / `THR_TH` là ngưỡng
  (theo đơn vị kênh) >> (CH_W - TH_W), vì chỉ so sánh TH_W bit cao của kênh. `SYNC_MIN_US` luôn tính bằng us.
- PSLVERR: ghi vào thanh ghi RO, địa chỉ không tồn tại, hoặc không căn lề. `reg_err` chỉ phụ thuộc `paddr` và `pwrite`
  (regif lấy mẫu nó ở pha SETUP, trước khi có `pwdata`).
- Thanh ghi của tính năng đã bị tắt bằng tham số là RAZ/WI, không báo lỗi.
- INV = 1: dây SBUS đảo (đúng với receiver), hoặc PPM xung dương đo cạnh lên. INV = 0: UART không đảo, hoặc PPM đo cạnh xuống của chân.
  Một bit INV thay cho cả "đảo SBUS" lẫn "cạnh PPM", đỡ một flop.
- Đổi MODE / INV khi `EN = 0`.

## 4. Tham số, tối ưu mà vẫn linh hoạt, và số flop

Mọi núm đều được loại bỏ khi elaborate (không còn gì trong netlist). **Mặc định giữ nguyên hành vi đầy đủ**; muốn gọn thì bật từng núm,
và đọc `CAP3` để firmware biết bản build nào đang chạy.

| Tham số | Mặc định | Tác dụng |
|---|---|---|
| `CLK_HZ` | 50 000 000 | tick 1 us = round(CLK_HZ/1e6) clock, bit SBUS = round(CLK_HZ/1e5) clock |
| `NCH` | 8 | số kênh giữ lại, 1..16 (mỗi kênh tốn 2 x CH_W flop) |
| `CH_W` | 12 | độ rộng kênh 11..16 |
| `AGE_W` | 10 | độ rộng bộ đếm tuổi + TIMEOUT (1023 ms) |
| `CNT_W` | 8 | độ rộng FRAMES / ERRORS |
| `SBUS_EN` / `PPM_EN` | 1 / 1 | bỏ một bộ giải mã (và phần buffer chỉ nó cần) |
| `HAS_DIAG` | 1 | 0: bỏ FRAMES, ERRORS, ERRSEEN (2 x CNT_W + 1 flop) |
| `HAS_SW` | 1 | 0: bỏ decode arm/ga, `rc_arm_o = rc_thr_low_o = 0` |
| `BAUD_REG` | 0 | 1: BAUD_DIV là thanh ghi RW (thêm BAUD_W flop) |
| `MS_EXT` | 0 | 1: lấy xung 1 ms từ `tick_ms_i` (bớt 10 flop) |
| `APB_LIGHT` | 0 | 1: PRDATA/PSLVERR tổ hợp, không dùng regif (bớt 33 flop, đổi lại đường đọc nằm trong pha ACCESS) |
| `SYNC_STAGES` | 2 | số tầng đồng bộ chân RC |
| `TOUT_RST` / `SYNC_RST` | 100 / 3000 | giá trị reset của TIMEOUT_MS / SYNC_MIN_US |
| **`RD16`** | 0 | 1: mọi giá trị đọc nằm trong `[15:0]`, 16 flop `prdata` phía trên thành hằng 0 và được synthesis loại (bớt tới 16 flop, mux đọc hẹp một nửa). ID chuyển sang thanh ghi `ID` |
| **`TH_W`** | 16 (kẹp về CH_W) | độ rộng ngưỡng arm/ga, so sánh TH_W bit cao của kênh. `TH_W=8` bớt 12 flop và rút ngắn bộ so sánh. Độ phân giải ngưỡng = 2^(CH_W-TH_W) đơn vị kênh |
| **`SYNC_REG`** / `SYNC_POW` | 1 / 11 | `SYNC_REG=0`: khoảng sync PPM cố định 2^SYNC_POW us (2048), không có thanh ghi và **không có bộ so sánh biến** (bớt 12 flop và đường số 3). Kênh PPM dài nhất phải ngắn hơn ngưỡng này |
| **`PPM_SHIFT`** | 0 | kênh PPM = us >> PPM_SHIFT (0..2). Với `PPM_SHIFT=1` thì `CH_W=11` đủ cho PPM đến 4095 us, nên cả SBUS lẫn PPM dùng chung kênh 11 bit: bớt 2 x NCH flop mỗi bit CH_W, đổi lại 1 bit timer. Độ phân giải PPM 2 us |

### Số flop đo thật (Quartus Prime 25.1 Lite, Cyclone V 5CSXFC6D6F31C6, `PERIOD=6`, 50 MHz)

| Cấu hình | **Flop thiết kế** | Flop nhân đôi bởi fitter | Total registers | ALM | Fmax 85°C / 0°C | Setup slack @ 6 ns |
|---|---|---|---|---|---|---|
| Mặc định | **407** | 61 | 468 | 510 | 212,45 / 212,13 MHz | +1,286 ns |
| `CH_W=11` + `PPM_SHIFT=1` | (chưa tách) | (chưa tách) | 462 | 471 | 197,90 / 198,18 MHz | +0,947 ns |
| Compact (`RD16=1 TH_W=8 SYNC_REG=0 CH_W=11 PPM_SHIFT=1`) | **358** | 66 | 424 | 430 | 194,97 / 195,47 MHz | +0,871 ns |

- **Compact so với mặc định: -49 flop thiết kế (-12,0 %) và -80 ALM (-15,7 %)**, timing vẫn đạt ở 166,67 MHz.
- "Flop thiết kế" = dòng `Design implementation registers` của báo cáo fitter. Đây là số có ý nghĩa cho ASIC. "Flop nhân đôi" (`Routing optimization registers`, nhãn `~DUPLICATE`) do bộ định tuyến của Quartus thêm vào để cải thiện định tuyến, chỉ có trong lần fit này và thay đổi giữa các lần chạy. Đừng so sánh `Total registers` giữa các cấu hình.
- Số đếm tay (bảng bên dưới) sát số đo thật: mặc định 416 so với 407 (+2,2 %), compact 360 so với 358 (+0,6 %).
- 226 trong 468 flop của bản mặc định có reset async; phần còn lại là flop dữ liệu không reset.
- Net fanout lớn nhất (ứng viên khi cần thêm slack): `commit` (121), `mode_q` (113), `we_q` của SBUS (111).

### Số flop đếm tay từ RTL (chưa qua synthesis, thấp hơn số đo thật)

| Cấu hình | Flop |
|---|---|
| Mặc định (SBUS + PPM, 8 kênh, 12 bit, đủ diag và decode, regif) | **416** |
| Chỉ `RD16=1` | 400 |
| Chỉ `TH_W=8` | 404 |
| Chỉ `SYNC_REG=0` | 404 |
| Chỉ `PPM_SHIFT=1`, `CH_W=11` | 397 |
| **Gọn (cả bốn núm trên)** | **360** (-13 %) |
| Gọn + `NCH=6` | 322 |
| Gọn + `NCH=6`, `CNT_W=4`, `AGE_W=8`, `MS_EXT=1` | 300 |
| Gọn + `NCH=6`, `HAS_DIAG=0`, `AGE_W=8`, `MS_EXT=1` | 291 |
| Gọn + `APB_LIGHT=1` (thay `RD16`) | 343 |
| Chỉ SBUS, 4 kênh 11 bit, không diag/decode, `MS_EXT=1`, `APB_LIGHT=1` | **180** |

Con số `RD16` giả định synthesis loại các flop có D hằng 0 và reset 0 (hầu hết tool làm vậy); kiểm tra trong báo cáo thật.
Phân bổ cấu hình "Gọn + NCH=6" (322): regif 17, tick 18, đồng bộ chân 2, cấu hình 37, timer khoảng 15, SBUS 38, PPM 9,
work buffer 72, thanh ghi kênh 66, trạng thái / tuổi / bộ đếm 36, decode arm/ga 12.

Những gì đã làm sẵn để giảm flop mà không mất tính năng:

- Một buffer làm việc dùng chung cho SBUS (dịch từng byte) và PPM (ghi theo chỉ số): chế độ loại trừ nhau, tiết kiệm khoảng 88 flop.
- Một timer khoảng (us) dùng chung: SBUS đo thời gian im lặng, PPM đo khoảng giữa hai cạnh.
- Dữ liệu (work, kênh) không reset.
- SBUS chỉ giữ `ceil(NCH x 11 / 8)` byte đầu, phần còn lại bị bỏ qua.
- Tích lũy parity ngay khi bit đến, nên không có cây XOR 8 đầu vào trên đường dừng bit.
- Dùng chung một bộ so sánh và một mux kênh cho cả hai đầu ra arm / ga (luân phiên mỗi clock).
- Dùng `nexa_cdc_sync` chuẩn của dự án cho chân vào.
- Bộ đếm bit SBUS là bộ đếm xuống: chỉ cần trừ một và dò bằng không.

Chưa làm (đánh đổi linh hoạt): lấy bit SBUS từ tick 1 us (bỏ 5 flop nhưng chỉ chạy được baud là bội của 1 us, và cần `BAUD_DIV` tính bằng us);
bộ đếm tuổi đếm xuống (bỏ một bộ so sánh nhưng `AGE_MS` đọc ra thời gian còn lại);
bỏ buffer làm việc (-96 flop nhưng mất tính nguyên tử của frame); chèn ICG hoặc latch cho hai mảng dữ liệu (chỉ hợp ASIC, phá quy tắc "không gating, không latch").

## 5. Timing và slack

Mọi đường đều một chu kỳ, không multicycle, không latch, không clock gating, đầu ra đều là flop.
Các đường dài nhất theo cấu trúc (chưa có số từ tool):

1. `paddr` -> giải mã thanh ghi -> AND-OR đọc -> flop `prdata` của regif (pha SETUP). Đây là đường phụ thuộc nhiều nhất
   vào `IO_FRAC` trong SDC. Mux đọc là AND-OR cân bằng, không phải chuỗi ưu tiên.
   Với `APB_LIGHT=1` đường này kết thúc ở cổng `prdata`: chỉ dùng khi còn dư timing.
2. `sel_q` -> so sánh `>=` (CH_W bit) -> flop arm / thr.
3. `tmr_q` -> so sánh `>=` -> `long_q` / `gap_q` / `ok_q`.
4. `byte_v_q` -> số học chỉ số frame (5 bit) -> `fidx_q`.
5. `cnt_q` trừ một + dò bằng không -> bộ tuần tự bit SBUS.
6. `age_q < tout_q` -> `fresh_q` / `fs_q`.

Các biện pháp giữ đường ngắn:

- Cờ so sánh được đăng ký (`gap_q`, `long_q`, `ok_q`, `fresh_q`, `fs_q`): bộ so sánh rộng chỉ nối một flop, không nối tiếp nhau.
  Cờ chậm đúng một clock, không ảnh hưởng vì tick nhỏ nhất là 1 us (50 clock).
- Pipeline hai tầng cho decode arm/ga: mux kênh -> flop -> so sánh -> flop.
- Ghi buffer SBUS bằng xung đăng ký (`we_q`, byte lấy từ thanh ghi dịch của bộ thu, đứng yên >= 10 us sau mỗi byte):
  không có thanh ghi sao chép byte.
- Không có thanh ghi nào dùng multicycle: các thanh ghi cấu hình ít khi ghi nhưng vẫn là đường một chu kỳ bình thường.
- Dữ liệu (work buffer, kênh) không reset: giảm diện tích và tải reset. Mọi lần đọc đều được chặn bằng `seen_q`, nên không lộ giá trị X ra bus.

Muốn thêm slack: dùng `APB_LIGHT=0`; `SYNC_REG=0` bỏ hẳn bộ so sánh biến của đường số 3; `TH_W=8` rút ngắn bộ so sánh của đường số 2;
`RD16=1` thu hẹp mux đọc của đường số 1; giảm `CH_W` / `AGE_W` / `NCH`; `HAS_SW=0` bỏ đường số 2.
Đo thật bằng `quartus/run_fmax.sh` (ví dụ `./run_fmax.sh p6 PERIOD=6`, đọc `results/p6.worst_paths.rpt`).

SDC cho ASIC: `constraints/nexa_rc.sdc` (chân `rc_in_i` là false path; hai flop đồng bộ phải đặt sát nhau).

## 6. Tích hợp (khi muốn ghép vào SoC, không sửa file gốc)

1. `nexa_addr_map.vh`: thêm `| (32'd1 << \`NEXA_APB_RC)` vào `NEXA_APB_SLOT_EN` (nếu không, mux APB sẽ cắt slot 14).
2. Board top: một instance `nexa_rc_slot` (SLOT = 14), OR ba vector `apb_pready_o` / `apb_pslverr_o` / `apb_prdata_o` vào
   `ext_pready` / `ext_pslverr` / `ext_prdata` hiện có. Truyền `CLK_HZ` đúng bằng tần số clock thật của SoC.
3. Nối chân `rc_in_i` ra pad; nối `rc_frame_o`, `rc_arm_o`, `rc_thr_low_o` vào `alive_i[...]`, `rc_arm_i`, `thr_low_i` của failsafe.
   Chọn heartbeat nào của failsafe là heartbeat RC theo cấu hình failsafe của bạn.
4. Firmware: dán `nexa_rc_map_snippet.h` vào `soc/fw/common/nexa_map.h`.

Nếu nối `tick_ms_i` từ timer: đặt `MS_EXT=1` (bớt 10 flop). Xung phải đồng bộ, rộng một clock.

## 7. Chạy kiểm tra

```
cd ip/nexa_rc/sim
./run_sim.sh            # QuestaSim GUI + waveform
./run_sim.sh batch      # Questa console, chỉ in FAIL / TB RESULT
./run_sim.sh iverilog   # Icarus Verilog
```

Từ thư mục gốc `nexa/`: `scripts/lint.sh nexa_apb_rc ip/nexa_rc/nexa_rc.f` và `scripts/synth_check.sh nexa_apb_rc ip/nexa_rc/nexa_rc.f`.

Testbench chạy ba cấu hình trên cùng một master APB và clock 50 MHz (khoảng 300 ms mô phỏng):

- **A** mặc định: SBUS (frame tốt, lỗi parity, sai header, sai end byte, cờ failsafe/lost/ch17/ch18, frame cụt rồi đồng bộ lại,
  CLR, mất link, tắt EN) rồi PPM (3 frame, lọc glitch, frame thiếu kênh, đổi SYNC_MIN), kiểm tra arm / ga ở cả hai chế độ.
- **B** gọn: SBUS 4 kênh 11 bit, `BAUD_REG=1` chạy ở 200 kbaud, `MS_EXT=1`, `APB_LIGHT=1`, thanh ghi RAZ/WI và PSLVERR.
- **C** chỉ PPM và bản **gọn**: 6 kênh 11 bit, `PPM_SHIFT=1`, `TH_W=8`, `SYNC_REG=0`, `RD16=1`, 3 tầng đồng bộ;
  dạng sóng thường và đảo (`INV=0`), kiểm tra giá trị kênh = us/2, ngưỡng arm thô, sync cố định 2048 (ghi bị bỏ), mọi lần đọc nằm trong 16 bit.

### Testbench mở rộng (`tb/tb_nexa_rc_ext.v`)

Bổ sung cho `tb_nexa_rc.v`, bảy bench chạy song song, mỗi bench có clock, DUT và master APB riêng:

| Bench | Cấu hình | Nội dung |
|---|---|---|
| 0 | preset compact (`RD16=1 TH_W=8 SYNC_REG=0 CH_W=11 PPM_SHIFT=1`), SBUS + PPM, 8 kênh | thanh ghi CAP / ID / CAP3, mọi lần đọc nằm trong 16 bit, byte strobe, ngưỡng arm / ga thô đúng tại biên (124 so với 125), SBUS, PPM (giá trị = us/2) |
| 1 | mặc định, clock 100 MHz | bộ chia bit SBUS, tick us / ms |
| 2 | mặc định, clock 27 MHz | `US_DIV = 27`, bit SBUS 270 clock |
| 3, 4 | mặc định, bộ phát SBUS chậm / nhanh 3 % | lấy mẫu giữa bit còn đúng |
| 5 | `NCH=1`, `CNT_W=4`, `AGE_W=6`, chỉ SBUS | 17 frame liền nhau không nghỉ, FRAMES và ERRORS bão hòa ở 15, AGE bão hòa ở 63, giá trị kênh 0 và 2047, kênh không tồn tại báo PSLVERR |
| 6 | `NCH=16` | đủ 22 byte dữ liệu SBUS, 16 kênh PPM, SBUS 0 và 2047, PPM 250 us và 2990 us |

Mọi bench còn kiểm tra `AGE_MS` khoảng 20 ms sau frame cuối (độ chính xác tick ms ở clock của bench).
Chạy trên Windows: `sim\run_sim_ext.bat` (hoặc `vsim -do run_sim_ext.do` để mở GUI). File `.do` là script Tcl của Questa, không chạy trực tiếp trong shell. Trên Linux hoặc WSL có Questa / Icarus dạng Linux: `./run_sim.sh ext` hoặc `./run_sim.sh ext-iverilog`. Khoảng 175 ms mô phỏng, bảy DUT: mất vài phút.

## 8. Giới hạn đã biết

- Clock không phải số MHz nguyên: tick 1 us là round(CLK_HZ/1e6) clock, giá trị PPM lệch tối đa khoảng 1/(2 x CLK_MHZ).
- `BAUD_DIV` phải >= 4. Một bit SBUS được lấy mẫu một lần ở giữa bit (không lấy đa số).
- SBUS: đầu byte kết thúc được chấp nhận khi nibble thấp là 0x0 hoặc 0x4 (0x00, 0x04, 0x14, 0x24, 0x34).
- Chưa có Mixer, Position: `rc_data_o` là đầu ra dùng chung cho chúng.
