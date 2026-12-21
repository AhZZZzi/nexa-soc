# nexa_fusion: Bộ hòa trộn cảm biến Flight/Flow (APB slot 16, 0x4001_0000)

Khối **hòa trộn cảm biến phần cứng** (complementary sensor fusion) chạy tuần tự trên 1 bộ nhân 24×16 dùng chung, tổng hợp trạng thái bay từ IMU (gyro sau lọc + accel), optical flow (`DX/DY` Q8.4 từ Vision Acc hoặc APB) và cảm biến độ cao (ToF/baro) với độ trễ ~24 chu kỳ clock mỗi mẫu.

## 1. Kiến trúc
```
                       nexa_fusion  (1 clock, reset async mức thấp)
  gyro_data_i[AXES*16] ──► trừ bias GBIAS ──► lọc bù attitude (roll/pitch) ──► att_o[31:0]
  acc_data_i[AXES*16]  ──► trừ off AOFF  ──┘         │
                                           khử quay  ▼
  flow_data_i (DX, DY) ──► (flow - k_gyro*gcorr) * K_FLOW * max(alt, H_MIN) ──► vflow
                                                     │
  alt_i (ToF/baro)     ──► lọc bù Z/VZ + tích phân vận tốc/vị trí ─────────► vel_o, pos_o
                                                     ▲
  APB ── nexa_apb_regif ── thanh ghi cấu hình & trạng thái (IRQ DONE/OVR)
```

- Toàn bộ datapath dùng **1 bộ nhân có dấu 24×16** + 1 thanh ghi tích 40-bit theo FSM micro-sequenced.
- Các thanh ghi trung gian đặt trong khối `always @(posedge clk)` không async reset để giảm fanout cây reset khi làm layout OpenLane.

## 2. Tham số
| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `AXES` | `3` | Số trục: `2` (XY) hoặc `3` (XY + Z) |
| `FLOW_EN` | `1` | `1` = bật nhánh khử quay & hòa trộn optical flow; `0` = cắt gọn logic flow |
| `ATT_EN` | `1` | `1` = bật lọc bù thái độ `roll`/`pitch`; `0` = bỏ qua nhánh attitude |

## 3. Chân giao tiếp
| Nhóm | Chân | Hướng | Ghi chú |
|---|---|---|---|
| Clock/reset | `clk`, `rst_n` | in | Reset async mức thấp |
| APB | `psel penable pwrite paddr[11:0] pwdata pstrb` / `prdata pready pslverr` | in / out | Không wait state, hỗ trợ `pstrb` |
| Gyro / Accel | `gyro_valid_i`, `gyro_data_i[AXES*16-1:0]`, `acc_valid_i`, `acc_data_i[AXES*16-1:0]` | in | Dữ liệu s16 `{z, y, x}`; khi `HW_TRIG=1`, `gyro_valid_i` tự kích chạy |
| Flow / Alt | `flow_valid_i`, `flow_data_i[31:0]`, `alt_valid_i`, `alt_i[15:0]` | in | Tùy chọn phần cứng; có thể ghi qua APB `FLOW_IN` / `ALT_IN` |
| Ngõ ra trạng thái | `out_valid_o`, `vel_o[AXES*16-1:0]`, `pos_o[AXES*16-1:0]`, `att_o[31:0]` | out | Đều xuất qua thanh ghi (registered) |
| Điều khiển / IRQ | `busy_o`, `irq_o` | out | `irq_o = IRQ_EN & (DONE | OVR)` |

## 4. Bản đồ thanh ghi (offset từ `0x4001_0000`)
| Offset | Tên | Truy cập | Bit | Reset |
|---|---|---|---|---|
| `0x000` | `CTRL` | RW | `[0]` EN, `[1]` HW_TRIG, `[2]` CLR (self-clr), `[3]` STEP (self-clr), `[4]` FLOW_HOLD, `[5]` IRQ_EN | `0x2` |
| `0x004` | `STATUS` | RO / W1C | `[0]` BUSY (RO), `[1]` OVR (W1C), `[2]` FLOW_SEEN (RO), `[3]` ALT_SEEN (RO), `[4]` DONE (W1C) | `0` |
| `0x008` | `SAMPLES` | RO | `[15:0]` số mẫu đã xử lý xong | `0` |
| `0x00C` | `OVERRUN` | RO | `[15:0]` số trigger bị rớt khi đang `BUSY` | `0` |
| `0x010` | `INFO` | RO | `[7:0]` VER (`1`), `[15:8]` AXES, `[16]` FLOW_EN, `[17]` ATT_EN | `0x00030301` |
| `0x014` | `CFG_DT` | RW | `[7:0]` DT_G, `[15:8]` DT_A, `[23:16]` DT_P, `[31:24]` ALPHA_ATT | `0x08101010` |
| `0x018` | `CFG_FLOW` | RW | `[15:0]` K_FLOW (Q8.8), `[23:16]` K_GYRO, `[31:24]` ALPHA_FLOW | `0x80000100` |
| `0x01C` | `CFG_ALT` | RW | `[7:0]` ALPHA_Z, `[15:8]` ALPHA_VZ, `[31:16]` H_MIN | `0x01002040` |
| `0x020` | `FLOW_IN` | RW | `[15:0]` DX, `[31:16]` DY (ghi sẽ latch pending flow) | `0` |
| `0x024` | `ALT_IN` | RW | `[15:0]` độ cao s16 (ghi sẽ latch pending alt) | `0` |
| `0x030..0x038` | `GYRO_IN[a]` | RW | `[15:0]` gyro s16 trục `a = 0..AXES-1` | `0` |
| `0x040..0x048` | `ACC_IN[a]` | RW | `[15:0]` accel s16 trục `a = 0..AXES-1` | `0` |
| `0x050..0x058` | `GBIAS[a]` | RW | `[15:0]` gyro bias s16 (khóa khi `BUSY`) | `0` |
| `0x060..0x068` | `AOFF[a]` | RW | `[15:0]` accel offset s16 (khóa khi `BUSY`) | `0` |
| `0x100..0x108` | `VEL[a]` | RO | `[15:0]` vận tốc s16 | `0` |
| `0x110..0x118` | `POS[a]` | RO | `[15:0]` vị trí s16 | `0` |
| `0x120..0x124` | `ATT[k]` | RO | `[15:0]` góc nghiêng (`k=0` roll, `k=1` pitch) | `0` |

## 5. Mô phỏng & kiểm chứng
```bash
./ip/nexa_fusion/sim/run_sim.sh            # QuestaSim GUI + waveform
./ip/nexa_fusion/sim/run_sim.sh --batch    # QuestaSim console
./ip/nexa_fusion/sim/run_sim.sh --iverilog # Icarus Verilog console
python3 ip/nexa_fusion/sim/nexa_fusion_check.py mutate
```
