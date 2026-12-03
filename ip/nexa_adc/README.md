# nexa_adc: bộ điều khiển SAR ADC (APB slot 22, 0x4001_6000)

Khối **digital** của một SAR ADC: định thời lấy mẫu, thanh ghi xấp xỉ liên tiếp (SAR), quét kênh,
FIFO kết quả, so sánh cửa sổ, ngắt. Phần **analog** (mux, sample&hold, CDAC, comparator) là macro riêng
nối qua 5 chân, nên đổi macro khi làm ASIC không phải sửa RTL.

Phiên bản: **1.4**. Bản v1.3 đã PASS trên QuestaSim 2025.2 (`TB RESULT: PASS (186 checks)`, 22 nhóm test).
v1.4 (timing, độ bền, assertion) thêm test 23 và cần chạy lại.

## 1. Kiến trúc
```
                       nexa_apb_adc  (1 clock, reset async mức thấp)
 APB ── nexa_apb_regif ── thanh ghi ──┬─ nexa_adc_tick    clock-enable = clk/(DIV+1)
                                      ├─ nexa_adc_seq     quét kênh, lặp N lần (oversampling)
 ext_trig_i[N] ─ 2FF ─ chọn nguồn ────┤        │ start/busy/done
        ─ cạnh lên/xuống ─ pend ──────┤─ nexa_adc_sar     định thời mẫu + SAR one-hot, 1 bit/tick
                                      ├─ nexa_adc_avg     cộng dồn 2^n mẫu rồi dịch (tuỳ chọn)
                                      ├─ nexa_adc_wdog    so sánh cửa sổ thấp/cao cho 1 kênh*
                                      └─ nexa_sync_fifo   {kênh,dữ liệu}; thanh ghi DATAn; IRQ
                                              │ biên analog
  adc_pd_o  adc_smp_o  adc_ch_o[2:0]  adc_dac_o[RES-1:0]  ◄─ adc_cmp_i
```
\* `nexa_adc_wdog` là **bộ so sánh cửa sổ** (kiểu "analog watchdog" của ADC), không phải watchdog timer.
Nó chỉ phát hiện giá trị ngoài ngưỡng và báo cờ/IRQ, còn quyết định làm gì thuộc về khối khác.

## 2. Tham số
| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `NUM_CH` | 4 | số kênh analog, 1..8 |
| `RES` | 12 | độ phân giải, 8..16 |
| `FIFO_AW` | 3 | độ sâu FIFO = 2^FIFO_AW |
| `HAS_FIFO` | 1 | 0 = bỏ hẳn FIFO |
| `CMP_SYNC` | 1 | 1 = đồng bộ comparator bằng 2 FF (khi đó `DIV >= 2`); 0 = macro đã trả kết quả đồng bộ clk |
| `NUM_TRIG` | 1 | số nguồn trigger ngoài, 1..8 |
| `OVS_MAX` | 0 | log2 oversampling tối đa, 0..7; 0 = không có phần cứng trung bình |
| `HAS_TEST` | 1 | 1 = có chế độ tự kiểm tra số |
| `RES_PIPE` | 0 | 1 = thêm một tầng đăng ký trên đường kết quả (cắt đường `done` -> FIFO/DATAn/cửa sổ khi chạy clock cao, tốn khoảng RES+4 flop); bị bỏ qua khi `OVS_MAX > 0` vì tầng trung bình đã có pipeline |

## 3. Chân
| Nhóm | Chân | Hướng | Ghi chú |
|---|---|---|---|
| Clock/reset | `clk`, `rst_n` | in | reset async, nhả đồng bộ do SoC |
| APB | `psel penable pwrite paddr[11:0] pwdata pstrb` / `prdata pready pslverr` | in / out | không wait state |
| Macro analog | `adc_pd_o` | out | 1 = tắt nguồn macro (= ~EN) |
| | `adc_smp_o` | out | 1 = S/H đang bám tín hiệu; giữ giá trị khi xuống 0 |
| | `adc_ch_o[2:0]` | out | chọn kênh mux, ổn định suốt cửa sổ lấy mẫu |
| | `adc_dac_o[RES-1:0]` | out | mã thử cho CDAC, đổi tại mỗi tick |
| | `adc_cmp_i` | in | 1 nếu Vin >= mã DAC |
| Trigger | `ext_trig_i[NUM_TRIG-1:0]` | in | bất đồng bộ được |
| Stream | `stream_vld_o`, `stream_ch_o[2:0]`, `stream_data_o` | out | xung 1 clk cho mỗi kết quả cuối |
| Ngắt | `irq_o` | out | mức, có đăng ký |

Các chân analog ra thẳng từ flop để không glitch. `adc_smp_o` hạ xuống cùng cạnh clock mà `adc_dac_o` nhận mã thử đầu tiên.

## 4. Bản đồ thanh ghi (offset từ 0x4001_6000)
Ghi theo byte-strobe được; các byte không được ghi giữ nguyên giá trị. Địa chỉ không có, không căn lề,
ghi vào thanh ghi chỉ đọc, hoặc `DATAn` với n >= NUM_CH đều trả `PSLVERR`.

| Offset | Tên | Truy cập | Bit | Reset |
|---|---|---|---|---|
| 0x000 | CTRL | RW | [0] EN, [1] CONT, [2] EXT_TRIG_EN, [3] START (chỉ ghi, đọc 0), [4] FIFO_EN | 0 |
| 0x004 | STATUS | W1C / RO | W1C: [0] EOS, [1] OVR, [2] WD_LO, [3] WD_HI. RO: [8] BUSY, [9] FIFO_EMPTY, [10] READY | 0x200 |
| 0x008 | IRQ_EN | RW | [0] EOS, [1] OVR, [2] WD_LO, [3] WD_HI, [4] FIFO_NE | 0 |
| 0x00C | CLKCFG | RW | [7:0] DIV, [11:8] SMP, [23:16] STARTUP | 0x00040203 |
| 0x010 | CHEN | RW | [NUM_CH-1:0] bật kênh | 0 |
| 0x014 | WDCTRL | RW | [0] EN, [10:8] CH | 0 |
| 0x018 | WD_LO | RW | [RES-1:0] | 0 |
| 0x01C | WD_HI | RW | [RES-1:0] | tất cả 1 |
| 0x020..0x03C | DATAn | RO | [RES-1:0] kết quả mới nhất, [31] NEW (xoá khi đọc) | 0 |
| 0x040 | FIFO | RO | [15:0] dữ liệu, [18:16] kênh, [31] EMPTY; **đọc là lấy ra** | EMPTY |
| 0x044 | FSTAT | RO | [FIFO_AW:0] số phần tử | 0 |
| 0x050 | TRIGCFG | RW | [2:0] SRC, [5:4] EDGE (bit0 cạnh lên, bit1 cạnh xuống; 00 = không) | 0x10 |
| 0x054 | OVSCFG | RW | [2:0] n: mỗi kênh đổi 2^n lần rồi lấy trung bình (kẹp về OVS_MAX) | 0 |
| 0x058 | TESTCFG | RW | [0] TEST_EN | 0 |
| 0x05C | TESTCODE | RW | [RES-1:0] | 0 |
| 0xF00 | ID | RO | [31:16] = 0x4144 ('AD'), [15:8] = RES, [7:0] = NUM_CH | |
| 0xF04 | CAP | RO | [7:0] FIFO_AW, [8] CMP_SYNC, [9] HAS_FIFO, [10] HAS_TEST, [11] RES_PIPE, [14:12] OVS_MAX, [19:16] NUM_TRIG | |

## 5. Hoạt động và thời gian
- **Tick** = `DIV+1` clk. **Một lần chuyển đổi** = `(SMP+1) + RES` tick (cộng tối đa 1 tick chờ SAR nhận lệnh).
  Ví dụ clk 50 MHz, 12 bit, DIV=3, SMP=2: 15 tick x 4 clk = 60 clk = 1,2 us, khoảng 833 kS/s trên một kênh.
- **Một lần quét** = mọi kênh đã bật, theo thứ tự tăng dần, mỗi kênh 2^OVS lần. `CONT=1` thì tự lặp lại cho đến khi xoá `CONT` (kết thúc ở cuối lượt quét đang chạy) hoặc `EN=0` (dừng ngay, không có EOS).
- **Khởi động**: `STARTUP` tick sau khi `EN` lên 1 thì `READY=1` (bộ đếm lùi, zero-detect có đăng ký). Trigger đến sớm hơn vẫn được xếp hàng.
- **Trigger** (START hoặc cạnh ngoài) được xếp hàng 1 mức, xoá khi `EN=0`. Trigger khi `CHEN=0` bị bỏ
  (nên `BUSY` không bao giờ kẹt): hãy ghi `CHEN` trước `START`.
- **Thứ tự cập nhật**: dữ liệu luôn hiện trước `EOS` (khi không oversampling hiện sớm hơn 1 clk, khi oversampling
  EOS đến sau kết quả cuối 3 clk, dữ liệu 1 clk trước đó). `BUSY` phủ cả pipeline trung bình, nên đọc `DATA`
  ngay khi `BUSY` rơi là hợp lệ.
- **FIFO**: chỉ nhận khi `FIFO_EN=1`. Đầy thì **mẫu mới bị bỏ** và `OVR` được set. Đọc `FIFO` lấy phần tử ra.
- **Cửa sổ**: mỗi kết quả của kênh `WDCTRL.CH` nhỏ hơn `WD_LO` set `WD_LO`, lớn hơn `WD_HI` set `WD_HI` (cờ dính, xoá bằng ghi 1).
- **Tự kiểm tra**: `TEST_EN=1` thay comparator bằng `TESTCODE >= DAC`; kết quả chuyển đổi phải bằng đúng `TESTCODE`
  với mọi giá trị analog đầu vào. Dùng khi bring-up hoặc test sản xuất.
- **Ngắt**: `irq_o = |(nguồn & IRQ_EN)`, nguồn = {FIFO_NE, WD_HI, WD_LO, OVR, EOS}; các cờ dính xoá bằng W1C, `FIFO_NE` theo mức FIFO.

## 6. Hướng dẫn lập trình (dùng `nexa_adc_map_snippet.h`)
```c
/* 1) Một lượt quét, polling */
ADC_CLKCFG = (4u << 16) | (2u << 8) | 3u;       /* STARTUP 4, SMP 2, DIV 3 */
ADC_CHEN   = 0x3;                                /* ghi CHEN trước START */
ADC_CTRL   = ADC_CTRL_EN | ADC_CTRL_START;
while (!(ADC_STATUS & ADC_ST_EOS)) ;
ADC_STATUS = ADC_ST_EOS;
uint32_t v0 = ADC_DATA(0) & 0xFFFFu;

/* 2) Liên tục + FIFO */
ADC_CTRL = ADC_CTRL_EN | ADC_CTRL_CONT | ADC_CTRL_FIFO | ADC_CTRL_START;
for (;;) { uint32_t w = ADC_FIFO; if (w & ADC_FIFO_EMPTY) break;
           use(((w >> 16) & 7u), w & 0xFFFFu); }

/* 3) Báo pin yếu qua IRQ (kênh 1) */
ADC_WD_LO = 0x400; ADC_WDCTRL = (1u << 8) | 1u; ADC_IRQ_EN = 0x4 /* WD_LO */;

/* 4) Oversampling 8 lần (cần OVS_MAX >= 3) */
ADC_OVSCFG = 3;                                  /* chỉ đổi khi ADC rảnh */

/* 5) Chạy theo cạnh xuống của nguồn trigger 1 */
ADC_TRIGCFG = ADC_TRIG_FALL | 1u;
ADC_CTRL    = ADC_CTRL_EN | ADC_CTRL_EXT;

/* 6) Tự kiểm tra số (không cần macro analog) */
ADC_TESTCODE = 0x5A5; ADC_TESTCFG = 1;           /* một lượt quét -> DATA0 = 0x5A5 */
```

## 7. Hạn chế đã biết
- `OVSCFG` chỉ nên đổi khi ADC rảnh (một lượt quét đang chạy có thể trộn hai giá trị).
- Với `CMP_SYNC=1` phần cứng tự kẹp `DIV` về tối thiểu 2 (tick >= 3 clk); `CLKCFG` vẫn đọc lại đúng giá trị đã ghi.
- Mẫu mới nhất của mỗi kênh nằm trong `DATAn`; FIFO bỏ mẫu **mới** khi đầy (không ghi đè mẫu cũ).
- Một bộ cộng dồn dùng chung cho mọi kênh, nên oversampling tốn thời gian gấp 2^n lần mỗi kênh.

## 8. Layout / timing / portable
- **Đường tổ hợp dài nhất đã được cắt**: enable của engine chỉ là `en_q & ready_q` (không còn so sánh 8 bit);
  `RES_PIPE=1` cắt thêm đường `done` -> FIFO / `DATAn` / cửa sổ. Chưa có STA nên chưa có số MHz thật.
- **Thông lượng**: SAR tối đa 1 bit/clk (`DIV=0`, `CMP_SYNC=0`); chi phí số còn lại khoảng một tick mỗi lần chuyển đổi.
  Tốc độ lấy mẫu thực tế do macro analog quyết định (thời gian settle của DAC quyết định `DIV`).
- **Portable**: Verilog-2001 thuần, không primitive hãng, không `initial` ngoài `ifndef SYNTHESIS`,
  mảng nhớ chỉ trong `nexa_sync_fifo` (thay bằng RAM khi cần). `nexa_adc.f` theo đúng quy ước các IP khác nên dùng được với
  `scripts/lint.sh nexa_apb_adc ip/nexa_adc/nexa_adc.f` và `scripts/synth_check.sh nexa_apb_adc ip/nexa_adc/nexa_adc.f`.
- Một clock, enable thay cho clock chia; không clock gating, latch hay tri-state; mọi đường single-cycle.
- Hai đầu vào bất đồng bộ (`adc_cmp_i`, `ext_trig_i`) đi qua 2-FF `nexa_cdc_sync`.
- `constraints/nexa_adc.sdc` là mẫu SDC (clock, I/O, biên macro analog, false path cho 2 đầu vào bất đồng bộ).
  Các con số trong đó là giá trị tạm cần thay theo ngân sách của SoC.
- Diện tích: xem mục 8b (số đo thật trên Quartus). Ước tính tay trước đó (~390 flop) cao hơn thực tế vì trên FPGA mảng FIFO
  được ánh xạ vào RAM thay vì flop. `HAS_FIFO=0` bỏ hẳn FIFO; `OVS_MAX=3` thêm khoảng 40 flop và một bộ cộng 15 bit (ước tính tay).

## 8b. Đo timing / diện tích mà chưa cần ghép SoC
| Cần biết | Công cụ | Lệnh (từ gốc `nexa/` hoặc thư mục ghi chú) |
|---|---|---|
| Có lint sạch không | Verilator | `scripts/lint.sh nexa_apb_adc ip/nexa_adc/nexa_adc.f` |
| Số cell / flop, elaborate được không | Yosys | `scripts/synth_check.sh nexa_apb_adc ip/nexa_adc/nexa_adc.f` |
| **Fmax, slack, tài nguyên FPGA** | Quartus (cùng chip với SoC) | `cd ip/nexa_adc/quartus && quartus_sh -t nexa_adc_fmax.tcl [NAME=VALUE ...]` |
| Timing ASIC | OpenSTA / DC + file liberty | dùng `constraints/nexa_adc.sdc` |

Trên Windows chỉ cần chạy `quartus\run_fmax.bat base` (hoặc `run_fmax.bat pipe "RES_PIPE=1"`); kết quả được chép vào `quartus\results\<tag>.*`.

Để tìm Fmax thật, ép clock chặt hơn: `run_fmax.bat p6 "PERIOD=6"` (chu kỳ 6 ns). Khi slack âm thì Fmax khoảng `1 / (PERIOD - slack)`.

`nexa_adc_fmax.tcl` biên dịch riêng `nexa_apb_adc` trên Cyclone V `5CSXFC6D6F31C6`, clock 20 ns như SoC, mọi chân ngoài `clk`
và `rst_n` là virtual pin, nên chỉ đo đường nội bộ reg-to-reg. Có thể truyền tham số, ví dụ
`RES_PIPE=1 NUM_CH=8 RES=16 OVS_MAX=3`, để so sánh các cấu hình với nhau. Số FPGA dùng để so sánh các lựa chọn thiết kế và để
xem còn dư bao nhiêu so với 20 ns, không phải số ASIC. Ghép vào SoC chỉ cần ở bước cuối để chốt timing toàn chip
(đường APB từ cầu bus, placement chung).

### Kết quả đo (Quartus 25.1 Lite, Cyclone V 5CSXFC6D6F31C6, đường tải tay không tính I/O)
Cấu hình mặc định (`RES_PIPE=0`), clock ép chặt dần. Bộ fit chỉ tối ưu đến khi đạt yêu cầu, nên chu kỳ càng chặt thì
đường dài nhất càng được rút ngắn.

| Chu kỳ ép | Setup slack (Slow 85C) | Đường dài nhất | Fmax suy ra |
|---|---|---|---|
| 6 ns | +1,417 ns | 4,58 ns | khoảng 218 MHz |
| 5 ns | **+0,879 ns** | **4,12 ns** | **khoảng 243 MHz** |

Tại 5 ns cả 12 điều kiện (4 model x setup/hold/min pulse width) đều dương; hold nhỏ nhất +0,168 ns. Chưa tìm ra điểm gãy.
Mốc 20 ns (`RES_PIPE=1`) cho slack +13,7 ns nhưng không dùng suy Fmax vì bộ fit không tối ưu.

Tài nguyên (cấu hình mặc định, `.fit.summary`): **350 ALM** (dưới 1% của 41.910), **312 thanh ghi**, 120 bit block memory (1 RAM block,
đó là FIFO 15 bit x 8 từ), 0 DSP, 0 PLL. `clk` fanout 303, `rst_n` fanout 256. Quartus tự nhận 2 chuỗi đồng bộ 2 thanh ghi
(`adc_cmp_i`, `ext_trig_i`).

Kết luận: ở 50 MHz của SoC khối còn dư khoảng 16 lần, nên **không cần `RES_PIPE`**; nếu sau này cần chạy cao hơn, có
`worst_paths.rpt` để biết đường nào đang giới hạn. Lần chạy script tự xuất `results\<tag>.worst_paths.rpt`.

## 9. Kiểm chứng
| Thành phần | Nội dung |
|---|---|
| `tb/tb_nexa_adc.v` | tự kiểm tra, 5 DUT (4 kênh/12 bit, 2 kênh/8 bit offset +2 với `RES_PIPE`, 8 kênh/16 bit offset −5 với `RES_PIPE`, 1 kênh/10 bit không FIFO, 1 kênh/12 bit oversampling + 3 trigger), 23 nhóm test; cuối bài cộng bộ đếm assertion của mọi DUT |
| assertion trong RTL | chỉ chạy khi mô phỏng (`ifndef SYNTHESIS`), đếm vào `chk_err`: mask SAR one-hot, `smp_o` khớp trạng thái, SAR dừng sau `en=0`, mux kênh không đổi khi đang lấy mẫu, bộ đếm lặp, `done` lạc, độ sâu FIFO |
| `model/nexa_adc_macro_model.v` | model analog chỉ dùng khi mô phỏng (S/H, comparator có độ trễ, offset, bão hòa) |
| `tb/tb_nexa_adc_soc.v` | kiểm tra ghép sau `nexa_apb_mux` thật, không sửa file gốc (để dành cho giai đoạn ghép) |

Chạy: `cd sim && ./run_sim.sh`, tìm `TB RESULT: PASS`.

## 10. Danh sách file
`rtl/` (tick, sar, seq, avg, wdog, apb_adc, slot) · `model/` · `tb/` · `sim/` · `constraints/` · `nexa_adc.f`
· `nexa_adc_map_snippet.h`. `nexa_adc_slot.v` là wrapper cắm slot, chỉ dùng khi ghép vào SoC.
