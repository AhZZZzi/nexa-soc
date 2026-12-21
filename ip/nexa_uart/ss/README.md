# nexa_uart_ss - UART sub-system (one instance for the whole IP)

UART0 (debug), UART1 (MAVLink radio) and UART-GPS behind one module, speaking the
APB-vector contract of `nexa_soc_min` (one entry per 4 KB slot). Slots come from
`nexa_addr_map.vh` (`NEXA_APB_UART0/1/_UART_GPS` = 5, 6, 7).

| Ports | |
|---|---|
| `clk`, `rst_n` | async active-low reset |
| `apb_psel_i[31:0]` … `apb_pstrb_i` | from the SoC, `apb_paddr_i` is **[11:0]** (offset inside the slot) |
| `apb_pready_o[31:0]`, `apb_pslverr_o[31:0]`, `apb_prdata_o[32*32-1:0]` | only slots 5, 6, 7 are driven, everything else is 0: OR with the other blocks |
| pads | `uart0_rxd_i/txd_o`, `uart1_rxd_i/txd_o/cts_n_i/rts_n_o`, `gps_rxd_i/txd_o` |
| `irq_o[2:0]`, `dma_rx_req_o[2:0]`, `dma_tx_req_o[2:0]` | bit 0 = UART0, 1 = UART1, 2 = GPS |

Parameters: `CLK_HZ`, `BAUD_UART0/1/GPS` (baud at reset), `EN_UART0/1/GPS` (0 = port not
instantiated: no area, its slot still answers pready 1 / pslverr 1).

## Steps to put it in the SoC (not done here: it changes the SoC)

1. **Board top** (e.g. `fpga/de10/rtl/de10_top.v`): instantiate and merge the responses.
   `ext_pready` is already all ones there, so only `pslverr` and `prdata` need the OR.
```verilog
wire [`NEXA_APB_NUM_SLOTS-1:0]    uart_pready, uart_pslverr;
wire [`NEXA_APB_NUM_SLOTS*32-1:0] uart_prdata;
wire [2:0]                        uart_irq;
nexa_uart_ss u_uart (
    .clk(clk), .rst_n(rst_n),
    .apb_psel_i(apb_psel), .apb_penable_i(apb_penable), .apb_pwrite_i(apb_pwrite),
    .apb_paddr_i(apb_paddr[11:0]), .apb_pwdata_i(apb_pwdata), .apb_pstrb_i(apb_pstrb),
    .apb_pready_o(uart_pready), .apb_pslverr_o(uart_pslverr), .apb_prdata_o(uart_prdata),
    .uart0_rxd_i(UART0_RX), .uart0_txd_o(UART0_TX),
    .uart1_rxd_i(UART1_RX), .uart1_txd_o(UART1_TX),
    .uart1_cts_n_i(UART1_CTS_N), .uart1_rts_n_o(UART1_RTS_N),
    .gps_rxd_i(GPS_RX), .gps_txd_o(GPS_TX),
    .irq_o(uart_irq), .dma_rx_req_o(), .dma_tx_req_o()
);
// existing lines become:
//   ext_pslverr = (<dbgio term>) | uart_pslverr;
//   ext_prdata  = (<dbgio term>) | uart_prdata;
```
2. **`nexa_addr_map.vh`**: add the three slots to `NEXA_APB_SLOT_EN`, otherwise the bridge
   answers PSLVERR:
   `| (32'd1 << \`NEXA_APB_UART0) | (32'd1 << \`NEXA_APB_UART1) | (32'd1 << \`NEXA_APB_UART_GPS)`
3. **`nexa_soc_min.v`**: the SoC has no external interrupt input today
   (`irq_v = {24'd0, isp, cam1, npu, cam0, dma, 3'b000}`). Add `input wire [2:0] ext_irq_i`
   and put it in the free bits, for example
   `irq_v = {21'd0, ext_irq_i, isp_irq, cam1_irq, npu_irq, cam0_irq, dma_irq, 3'b000}`
   (UART0 = irq[8], UART1 = irq[9], GPS = irq[10]); connect `.ext_irq_i(uart_irq)`.
   Firmware must unmask those bits in the PicoRV32 irq mask.
4. **Pins / firmware**: assign the pads; use `sw/nexa_uart_regs.h` in firmware.
5. **Run** the SoC regression again.

The `dma_*_req_o` outputs are level requests for a future DMA; leave them open.

## Test
`sim/run_iverilog.sh` (iverilog) or `sim/run_sim.sh` (QuestaSim). `tb/tb_nexa_uart_ss.v`
drives the bus exactly like the SoC and checks: each port in its own slot, nothing outside
the three slots, isolation between the ports, other slots ignored, a serial ring
UART1 → GPS → UART0 → UART1, irq / dma vectors, a port switched off.
