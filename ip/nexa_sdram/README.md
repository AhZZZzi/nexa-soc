# nexa_sdram: Bộ điều khiển External SDRAM (AXI4 Slave, `0x8000_0000`)

Bộ điều khiển **SDR SDRAM ngoại vi** (Single-Data-Rate SDRAM) thay thế ô DDR trên bus AXI4 (`NEXA_S_DDR = 6`), thuần IEEE 1364-2001 Verilog, không phụ thuộc PHY/primitive hãng chip (chạy được trên DE10-Standard `IS42S16320F`, Xilinx, Lattice và OpenLane ASIC).

## 1. Kiến trúc & tính tương thích ASIC / đa nền tảng
```
  AXI4 Master (CPU/DMA/NPU/Vision/Debug)
        │  INCR burst + WSTRB + CHECK_RANGE (SLVERR)
        ▼
  nexa_sdram (1 clock, không tri-state nội bộ, mọi ngõ ra qua FF)
        ├── Init JEDEC: Wait -> PRE_ALL -> REF -> REF -> MRS (BL=1, CL=2/3)
        ├── Refresh định kỳ: T_REF_CYCLES tự xen vào S_IDLE
        ├── Row-open burst: giữ hàng mở liên tiếp trong burst, tự PRE+ACT khi qua hàng/bank
        └── Cổng tách chiều: sdram_dq_i / sdram_dq_o / sdram_dq_oe_o (nối IOBUF/pad ở chip top)
```

- **Vì sao chọn SDR SDRAM thay vì DDR3/DDR4**: DDR3/4 cần hard PHY (DLL, DQS delay calibration, OSERDES) gắn chặt theo từng dòng FPGA/PDK. SDR SDRAM chỉ cần 1 clock đồng bộ và I/O CMOS chuẩn nên layout OpenLane và porting sang bất kỳ chip nào đều sạch.
- **Tách `dq_i` / `dq_o` / `dq_oe_o`**: không đặt buffer 3-trạng thái (`inout` / `Z`) bên trong module IP, tuân thủ quy tắc chuẩn cell của OpenLane/Yosys.

## 2. Tham số mở rộng
| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `DQ_W` | `16` | Độ rộng data chip SDRAM ngoài: `16` (16-bit, DE10-Standard) hoặc `32` (32-bit) |
| `BA_W` / `ROW_W` / `COL_W` | `2` / `13` / `10` | Hình học SDRAM (`2, 13, 10, DQ_W=16` = **64 MB**) |
| `CAS_LAT` | `2` | CAS latency (`2` hoặc `3` chu kỳ) |
| `INIT_WAIT_CYCLES` | `10000` | Thời gian chờ ổn định nguồn (`200 µs @ 50 MHz`; rút ngắn khi sim) |
| `T_REF_CYCLES` | `390` | Chu kỳ tự động làm tươi (`~7.8 µs @ 50 MHz`) |
| `T_RP / T_RCD / T_RFC / T_MRD / T_WR` | `2 / 2 / 4 / 2 / 2` | Tham số timing JEDEC (theo số chu kỳ `clk`) |
| `CHECK_RANGE` / `WINDOW_BITS` | `1` / `30` | Trả `SLVERR` nếu truy cập vượt quá dung lượng SDRAM vật lý |

## 3. Chân giao tiếp SDRAM (nối ra pad ở top SoC/board)
- Điều khiển: `sdram_cke_o`, `sdram_cs_n_o`, `sdram_ras_n_o`, `sdram_cas_n_o`, `sdram_we_n_o`
- Địa chỉ & mask: `sdram_ba_o[BA_W-1:0]`, `sdram_addr_o[SDR_AW-1:0]`, `sdram_dqm_o[DQ_W/8-1:0]`
- Dữ liệu tách chiều: `sdram_dq_i[DQ_W-1:0]`, `sdram_dq_o[DQ_W-1:0]`, `sdram_dq_oe_o`
- Trạng thái: `init_done_o`, `busy_o`

## 4. Mô phỏng & kiểm chứng
```bash
./ip/nexa_sdram/sim/run_sim.sh            # QuestaSim GUI + waveform
./ip/nexa_sdram/sim/run_sim.sh --batch    # QuestaSim console
./ip/nexa_sdram/sim/run_sim.sh --iverilog # Icarus Verilog console
python3 ip/nexa_sdram/sim/nexa_sdram_check.py mutate
```
