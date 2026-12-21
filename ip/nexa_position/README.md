# nexa_position: Bộ điều khiển vị trí & độ cao tầng ngoài (APB slot 17, 0x4001_1000)

Khối **điều khiển vòng ngoài UAV** nối giữa `nexa_fusion` / `nexa_apb_rc` / `nexa_apb_failsafe` và vòng trong `nexa_pid` + `nexa_mixer`. Hỗ trợ 4 chế độ bay (`MANUAL`, `ALT_HOLD`, `POS_HOLD`, `LAND`) cùng cơ chế ép an toàn trực tiếp theo phần cứng từ Failsafe.

## 1. Kiến trúc
```
  pos_i, vel_i, att_i ──► vòng vị trí XY (P) ──► vòng vận tốc XY (P) ──► tilt_sp (roll, pitch)
  (từ nexa_fusion)                                                             │
                          vòng thái độ (P: att_sp - att) ◄─────────────────────┘
                                       │
  rc_data_i (từ RC) ──► deadband/scale ┴──► rate_sp_o[47:0] ──► nexa_pid.sp_ext_i
                                                                      │
  z_i, vz_i / LAND ───► vòng độ cao Z (PD) ──► thr_o[15:0]  ──► nexa_mixer.thr_ext_i
                                       ▲
  fs_action_i[1:0] (NONE/HOLD/LAND/KILL) + APB nexa_apb_regif
```

- **Failsafe override (`FS_OVR_EN=1`)**:
  - `HOLD (1)`: tự chốt vị trí hiện tại vào `POS_SP` ở cạnh lên và chuyển sang `POS_HOLD`.
  - `LAND (2)`: chuyển sang `LAND` (hãm vận tốc XY = 0, hạ độ cao theo `-LAND_VZ`, tự ngắt ga `LANDED` khi `pz <= H_LAND`).
  - `KILL (3)`: ép ngay `rate_sp_o = 0`, `thr_o = 0`.
- Toàn bộ phép nhân dùng **1 bộ nhân có dấu 17×16** tuần tự; thanh ghi datapath không đặt trên cây async reset.

## 2. Tham số
| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `AXES` | `3` | `2` (XY) hoặc `3` (XY + Z) |
| `RC_NCH` | `8` | Số kênh đóng gói trong `rc_data_i` |
| `RC_CHW` | `12` | Độ rộng mỗi kênh RC (khớp `nexa_apb_rc`) |
| `HAS_Z_HOLD` | `1` | `1` = bật vòng giữ độ cao & tự hạ cánh; `0` = chỉ pass-through throttle RC |
| `HAS_ATT_LOOP` | `1` | `1` = bật vòng P góc→tốc độ góc; `0` = xuất thẳng góc/RC ra `rate_sp_o` |

## 3. Chân giao tiếp
| Nhóm | Chân | Hướng | Ghi chú |
|---|---|---|---|
| Clock/reset | `clk`, `rst_n` | in | Reset async mức thấp |
| APB | `psel penable pwrite paddr[11:0] pwdata pstrb` / `prdata pready pslverr` | in / out | Không wait state, hỗ trợ `pstrb` |
| Trạng thái bay | `state_valid_i`, `vel_i[AXES*16-1:0]`, `pos_i[AXES*16-1:0]`, `att_i[31:0]` | in | Nhận trực tiếp từ `nexa_fusion` |
| RC & Failsafe | `rc_valid_i`, `rc_data_i[RC_NCH*RC_CHW-1:0]`, `fs_action_i[1:0]` | in | Từ `nexa_apb_rc` và `nexa_apb_failsafe` |
| Ngõ ra vòng trong | `out_valid_o`, `rate_sp_o[47:0]`, `thr_o[15:0]`, `mode_eff_o[1:0]` | out | Nối vào `nexa_pid.sp_ext_i` và `nexa_mixer.thr_ext_i` |
| Trạng thái / IRQ | `busy_o`, `irq_o` | out | `irq_o = IRQ_EN & (DONE | OVR)` |

## 4. Bản đồ thanh ghi (offset từ `0x4001_1000`)
| Offset | Tên | Truy cập | Bit | Reset |
|---|---|---|---|---|
| `0x000` | `CTRL` | RW | `[0]` EN, `[1]` HW_TRIG, `[3:2]` MODE (`0` MAN/`1` ALT/`2` POS/`3` LAND), `[4]` FS_OVR_EN, `[5]` CLR, `[6]` STEP, `[7]` LATCH_SP, `[8]` IRQ_EN | `0x12` |
| `0x004` | `STATUS` | RO / W1C | `[0]` BUSY, `[1]` OVR (W1C), `[2]` DONE (W1C), `[4:3]` MODE_EFF, `[6:5]` FS_ACT, `[7]` LANDED, `[8]` KILLED | `0` |
| `0x008` | `SAMPLES` | RO | `[15:0]` số chu kỳ đã tính | `0` |
| `0x00C` | `OVERRUN` | RO | `[15:0]` số trigger rớt khi `BUSY` | `0` |
| `0x010` | `INFO` | RO | `[7:0]` VER (`1`), `[15:8]` AXES, `[16]` HAS_Z, `[17]` HAS_ATT, `[23:18]` RC_NCH | `0x00230301` |
| `0x014` | `CFG_LIM` | RW | `[15:0]` TILT_MAX (`512`), `[31:16]` RATE_MAX (`2000`) | `0x07D00200` |
| `0x018` | `CFG_THR` | RW | `[15:0]` THR_HOVER (`1000`), `[31:16]` THR_MAX (`2047`) | `0x07FF03E8` |
| `0x01C` | `CFG_LAND` | RW | `[15:0]` LAND_VZ (`100`), `[31:16]` H_LAND (`50`) | `0x00320064` |
| `0x020` | `CFG_RCMAP` | RW | `[2:0]` CH_R, `[6:4]` CH_P, `[10:8]` CH_T, `[14:12]` CH_Y, `[31:16]` RC_MID (`1024`) | `0x04003210` |
| `0x024` | `CFG_RCSC` | RW | `[7:0]` SCALE_XY (`64`), `[15:8]` SCALE_YAW (`128`), `[23:16]` DEADBAND (`8`) | `0x00088040` |
| `0x028` | `CFG_KP_XY` | RW | `[15:0]` KP_POS_XY (`128`), `[31:16]` KP_VEL_XY (`128`) (Q8.8) | `0x00800080` |
| `0x02C` | `CFG_KP_Z` | RW | `[15:0]` KP_POS_Z (`128`), `[31:16]` KP_VEL_Z (`256`) (Q8.8) | `0x01000080` |
| `0x030` | `CFG_Z_EXT` | RW | `[15:0]` KD_VZ (`32`), `[31:16]` VEL_MAX (`512`) | `0x02000020` |
| `0x034` | `CFG_KP_ATT` | RW | `[15:0]` KP_ROLL (`256`), `[31:16]` KP_PITCH (`256`) (Q8.8) | `0x01000100` |
| `0x040..0x048` | `POS_SP[a]` | RW | `[15:0]` điểm đặt vị trí trục `a` | `0` |
| `0x050..0x058` | `POS_IN[a]` | RW | `[15:0]` vị trí đầu vào (khi cập nhật qua APB) | `0` |
| `0x060..0x068` | `VEL_IN[a]` | RW | `[15:0]` vận tốc đầu vào | `0` |
| `0x070..0x074` | `ATT_IN[k]` | RW | `[15:0]` góc đầu vào (`0` roll, `1` pitch) | `0` |
| `0x080..0x08C` | `RC_CH[j]` | RW | `[15:0]` kênh RC (`0=R, 1=P, 2=T, 3=Y`) | `1024 / 0` |
| `0x100..0x108` | `RATE_SP[a]` | RO | `[15:0]` tốc độ góc mục tiêu (`roll/pitch/yaw`) | `0` |
| `0x110` | `THR_OUT` | RO | `[15:0]` ga đầu ra u16 | `0` |
| `0x114` | `DBG_VSP` | RO | `[15:0]` VX_SP, `[31:16]` VY_SP | `0` |
| `0x118` | `DBG_ATTSP` | RO | `[15:0]` ROLL_SP, `[31:16]` PITCH_SP | `0` |

## 5. Mô phỏng & kiểm chứng
```bash
./ip/nexa_position/sim/run_sim.sh            # QuestaSim GUI + waveform
./ip/nexa_position/sim/run_sim.sh --batch    # QuestaSim console
./ip/nexa_position/sim/run_sim.sh --iverilog # Icarus Verilog console
python3 ip/nexa_position/sim/nexa_position_check.py mutate
```
