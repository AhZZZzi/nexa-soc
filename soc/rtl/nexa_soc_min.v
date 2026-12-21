//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_soc_min.v
//  Module      : nexa_soc_min
//  Description : Minimal NEXA-SoC: PicoRV32 CPU + DMA + camera interface +
//                NPU + bus subsystem (xbar, Boot ROM, SRAM, AXI-APB bridge,
//                SYSCTRL). Board-specific peripherals are NOT inside: the APB
//                master side is exported (apb_*_o / apb_*_i).
//  Clock/Reset : clk / rst_n (async assert, sync release inside)
//  Version     : 1.8
//  Notes       : - Master vector order in nexa_bus_top is {NPU, DMA, CPU}.
//                  CPU = lowest field, DMA = middle, NPU = highest.
//                - External AXI slaves: 0 = DMA registers (0x2000_0000),
//                  1 = NPU registers (0x2001_0000), 2 = camera 0 IF (0x2002_0000),
//                  3 = DDR (error slave), 4 = camera 1 IF (0x2003_0000).
//                  Error slaves answer DECERR and never hang the bus; replace
//                  each one when its block exists.
//                - Two cameras: cam0 = front (tracking), cam1 = down (landing,
//                  optical flow). Each has its own nexa_cam_if, register window,
//                  DVP pins and pixel clock.
//                - DMA interrupt -> PicoRV32 irq[3], camera 0 -> irq[4],
//                  NPU -> irq[5], camera 1 -> irq[6], ISP -> irq[7],
//                  PLIC -> irq[8], Timer -> irq[9] (all masked by default).
//                - Timer (APB slot 1, 0x4000_1000) and PLIC (APB slot 2,
//                  0x4000_2000) are inside nexa_soc_min (hidden from apb_psel_o).
//                  PLIC sources: 1..4 = Timer ch0..3, 5 = DMA, 6 = CAM0,
//                  7 = NPU, 8 = CAM1, 9 = ISP, 10 = CPU bus_err,
//                  11..16 = ext_irq_i[5:0] (board/external peripherals).
//                - ISP (APB slot 24, 0x4001_8000) sits between the cameras and
//                  the DMA: input 0 = camera 0 stream (front), input 1 = camera 1
//                  stream (down), output stream -> DMA stream input. With
//                  DMA.CTRL.STREAM = 1 and CAM.CTRL.SRC = 1 a frame goes camera
//                  -> ISP -> DMA -> memory; the ISP must be enabled (use 1:1 for
//                  a raw copy). With CAM.CTRL.SRC = 0 the CPU reads the frame
//                  through the camera DATA register, the ISP is not involved.
//                - ISP interrupt -> PicoRV32 irq[7]. The ISP slot is internal:
//                  it is hidden from the exported APB (apb_psel_o) and answers
//                  by itself, whatever the board top returns for that slot.
//                - cam0_pclk_i and cam1_pclk_i are asynchronous to clk (each
//                  camera IF has its own reset synchroniser and clock-domain
//                  crossing).
//                - APB slots 1..31 are exported. The integrator (board top or
//                  testbench) must answer EVERY slot marked in NEXA_APB_SLOT_EN:
//                  PREADY=1, PSLVERR=0, PRDATA=0 where no peripheral exists.
//                  rst_n_o is the synchronised reset for those peripherals.
//------------------------------------------------------------------------------
`include "nexa_addr_map.vh"

module nexa_soc_min #(
    parameter CLK_HZ           = 50_000_000,      // system clock frequency (Hz)
    parameter ROM_INIT_FILE    = "soc/fw/build/test_bus.hex",
    parameter CAM0_EXP_PIX     = 76800,           // expected pixels per camera 0 frame
    parameter CAM1_EXP_PIX     = 76800,           // expected pixels per camera 1 frame
    parameter PLIC_SYNC_STAGES = 0,               // 0 = sync clk domain, >=2 = async ext_irq_i
    parameter DBG_BAUD         = 115_200,         // UART->AXI debug baud rate
    parameter DBG_BIT_DIV      = 0,               // if >0, overrides (CLK_HZ/DBG_BAUD)-1
    parameter SDRAM_INIT_WAIT  = 0,               // if >0, overrides 200us@CLK_HZ
    parameter SDRAM_T_REF      = 0                // if >0, overrides ~7.8us@CLK_HZ
) (
    input  wire        clk,
    input  wire        rst_ext_n,
    input  wire [1:0]  boot_mode_i,
    input  wire [5:0]  ext_irq_i,                 // external IRQs (ORed on PLIC sources 12..16)
    output wire        trap_o,
    output wire        bus_err_o,
    // synchronised reset, for peripherals outside the SoC
    output wire        rst_n_o,
    // APB master side, for peripherals outside the SoC (slot 0 = SYSCTRL is inside)
    output wire [31:0]                       apb_paddr_o,
    output wire [`NEXA_APB_NUM_SLOTS-1:0]    apb_psel_o,
    output wire                              apb_penable_o,
    output wire                              apb_pwrite_o,
    output wire [31:0]                       apb_pwdata_o,
    output wire [3:0]                        apb_pstrb_o,
    input  wire [`NEXA_APB_NUM_SLOTS-1:0]    apb_pready_i,
    input  wire [`NEXA_APB_NUM_SLOTS-1:0]    apb_pslverr_i,
    input  wire [`NEXA_APB_NUM_SLOTS*32-1:0] apb_prdata_i,
    // DVP camera 0 pins (front)
    input  wire        cam0_pclk_i,
    input  wire        cam0_vsync_i,
    input  wire        cam0_href_i,
    input  wire [7:0]  cam0_data_i,
    // DVP camera 1 pins (down)
    input  wire        cam1_pclk_i,
    input  wire        cam1_vsync_i,
    input  wire        cam1_href_i,
    input  wire [7:0]  cam1_data_i,
    // IMU interface (I2C open-drain + SPI + data-ready INT)
    output wire        imu_scl_oe_o,
    output wire        imu_sda_oe_o,
    input  wire        imu_scl_i,
    input  wire        imu_sda_i,
    output wire        imu_spi_sck_o,
    output wire        imu_spi_mosi_o,
    output wire        imu_spi_cs_n_o,
    input  wire        imu_spi_miso_i,
    input  wire        imu_int_i,
    // PWM / DShot ESC motor outputs
    output wire [3:0]  esc_pin_o,
    // RC receiver (SBUS / PPM)
    input  wire        rc_in_i,
    // Failsafe external faults, pre-arm status, and outputs
    input  wire [3:0]  fs_flt_i,
    input  wire [3:0]  fs_prearm_i,
    output wire        motor_en_o,
    output wire [1:0]  fs_action_o,
    output wire        fs_active_o,
    output wire        wdt_rst_req_o,
    // UART0 (debug), UART1 (MAVLink radio), UART-GPS
    input  wire        uart0_rxd_i,
    output wire        uart0_txd_o,
    input  wire        uart1_rxd_i,
    output wire        uart1_txd_o,
    input  wire        uart1_cts_n_i,
    output wire        uart1_rts_n_o,
    input  wire        gps_rxd_i,
    output wire        gps_txd_o,
    // UART -> AXI Debug Bridge (master 4)
    input  wire        dbg_rxd_i,
    output wire        dbg_txd_o,
    // External SDR SDRAM interface (AXI slave 0x8000_0000, split DQ for ASIC/FPGA)
    output wire        sdram_cke_o,
    output wire        sdram_cs_n_o,
    output wire        sdram_ras_n_o,
    output wire        sdram_cas_n_o,
    output wire        sdram_we_n_o,
    output wire [1:0]  sdram_ba_o,
    output wire [12:0] sdram_addr_o,
    output wire [1:0]  sdram_dqm_o,
    input  wire [15:0] sdram_dq_i,
    output wire [15:0] sdram_dq_o,
    output wire        sdram_dq_oe_o,
    output wire        sdram_init_done_o,
    // SAR ADC analog boundary pins
    output wire        adc_pd_o,
    output wire        adc_smp_o,
    output wire [2:0]  adc_ch_o,
    output wire [11:0] adc_dac_o,
    input  wire        adc_cmp_i,
    // Peripheral I2C master (baro, mag, ToF; open-drain)
    output wire        i2c_scl_oe_o,
    output wire        i2c_sda_oe_o,
    input  wire        i2c_scl_i,
    input  wire        i2c_sda_i,
    // Power / Clock / Reset boundary (slot 23, UPF / external power switches)
    output wire        pwr_sleep_o,
    output wire        sw_rst_req_o,
    output wire [15:0] clk_en_o,
    output wire [3:0]  pwr_sw_o,
    output wire [3:0]  pwr_iso_o,
    output wire [3:0]  pwr_ret_o,
    input  wire [3:0]  pwr_ack_i,
    // SPI Flash / SD card controller (slot 13: CS0=Boot Flash, CS1=SD card)
    output wire        flash_sck_o,
    output wire        flash_mosi_o,
    output wire [1:0]  flash_cs_n_o,
    input  wire        flash_miso_i,
    // Programmable 16-bit GPIO pad interface (slot 25, pad-neutral split I/O)
    input  wire [15:0] gpio_i,
    output wire [15:0] gpio_o,
    output wire [15:0] gpio_oe_o,
    output wire [15:0] gpio_pu_o,
    output wire [15:0] gpio_pd_o
);

    localparam ID_W      = 4;
    localparam NUM_M     = `NEXA_AXI_NUM_M;        // 5: CPU, DMA, NPU, VISION, DEBUG
    localparam NUM_SLOTS = `NEXA_APB_NUM_SLOTS;
    localparam NUM_EXT   = `NEXA_AXI_NUM_EXT;      // 6: DMA, NPU, CAM0, DDR, CAM1, VISION

    // ---------------- reset synchroniser (async assert, sync release) ----------------
    reg [1:0] rst_sync_q;
    always @(posedge clk or negedge rst_ext_n) begin
        if (!rst_ext_n) rst_sync_q <= 2'b00;
        else            rst_sync_q <= {rst_sync_q[0], 1'b1};
    end
    wire rst_n = rst_sync_q[1];

    // ---------------- CPU master wires ----------------
    wire [ID_W-1:0] cpu_awid, cpu_arid;
    wire [31:0]     cpu_awaddr, cpu_araddr, cpu_wdata;
    wire [7:0]      cpu_awlen, cpu_arlen;
    wire [2:0]      cpu_awsize, cpu_arsize;
    wire [1:0]      cpu_awburst, cpu_arburst;
    wire [3:0]      cpu_wstrb;
    wire            cpu_awvalid, cpu_wlast, cpu_wvalid, cpu_bready;
    wire            cpu_arvalid, cpu_rready;
    wire            cpu_awready, cpu_wready, cpu_bvalid, cpu_arready, cpu_rvalid, cpu_rlast;
    wire [ID_W-1:0] cpu_bid, cpu_rid;
    wire [1:0]      cpu_bresp, cpu_rresp;
    wire [31:0]     cpu_rdata;

    // ---------------- DMA master wires ----------------
    wire [ID_W-1:0] dma_awid, dma_arid;
    wire [31:0]     dma_awaddr, dma_araddr, dma_wdata;
    wire [7:0]      dma_awlen, dma_arlen;
    wire [2:0]      dma_awsize, dma_arsize;
    wire [1:0]      dma_awburst, dma_arburst;
    wire [3:0]      dma_wstrb;
    wire            dma_awvalid, dma_wlast, dma_wvalid, dma_bready;
    wire            dma_arvalid, dma_rready;
    wire            dma_awready, dma_wready, dma_bvalid, dma_arready, dma_rvalid, dma_rlast;
    wire [ID_W-1:0] dma_bid, dma_rid;
    wire [1:0]      dma_bresp, dma_rresp;
    wire [31:0]     dma_rdata;
    wire            dma_irq;

    // ---------------- bus-side master vectors (5 masters: DBG, VIS, NPU, DMA, CPU) ----
    wire [NUM_M-1:0]         awready_v, wready_v, bvalid_v, arready_v, rvalid_v, rlast_v;
    wire [NUM_M*ID_W-1:0]    bid_v, rid_v;
    wire [NUM_M*2-1:0]       bresp_v, rresp_v;
    wire [NUM_M*32-1:0]      rdata_v;

    assign cpu_awready = awready_v[0];
    assign cpu_wready  = wready_v[0];
    assign cpu_bvalid  = bvalid_v[0];
    assign cpu_bid     = bid_v[ID_W-1:0];
    assign cpu_bresp   = bresp_v[1:0];
    assign cpu_arready = arready_v[0];
    assign cpu_rvalid  = rvalid_v[0];
    assign cpu_rlast   = rlast_v[0];
    assign cpu_rid     = rid_v[ID_W-1:0];
    assign cpu_rresp   = rresp_v[1:0];
    assign cpu_rdata   = rdata_v[31:0];

    assign dma_awready = awready_v[1];
    assign dma_wready  = wready_v[1];
    assign dma_bvalid  = bvalid_v[1];
    assign dma_bid     = bid_v[2*ID_W-1:ID_W];
    assign dma_bresp   = bresp_v[3:2];
    assign dma_arready = arready_v[1];
    assign dma_rvalid  = rvalid_v[1];
    assign dma_rlast   = rlast_v[1];
    assign dma_rid     = rid_v[2*ID_W-1:ID_W];
    assign dma_rresp   = rresp_v[3:2];
    assign dma_rdata   = rdata_v[63:32];

    // ---------------- CPU ----------------
    wire cam0_irq, cam1_irq, npu_irq, isp_irq, vision_irq;
    wire timer_irq, plic_irq, bus_err_w;
    wire [3:0] timer_ch_irq;
    wire [2:0] uart_irq;
    wire       fs_irq, adc_irq, i2c_irq, pwrclk_irq, flash_irq, loopsync_irq, gpio_irq;
    wire       dbg_cpu_halt_w, dbg_sys_rst_w;
    wire [31:0] irq_v = {21'd0, vision_irq, timer_irq, plic_irq, isp_irq, cam1_irq, npu_irq, cam0_irq, dma_irq, 3'b000};
    assign bus_err_o = bus_err_w;

    wire cpu_rst_n_w = rst_n & ~dbg_cpu_halt_w & ~dbg_sys_rst_w;

    nexa_cpu_top #(.ID_W(ID_W)) u_cpu (
        .clk(clk), .rst_n(cpu_rst_n_w),

        .m_awid(cpu_awid), .m_awaddr(cpu_awaddr), .m_awlen(cpu_awlen),
        .m_awsize(cpu_awsize), .m_awburst(cpu_awburst),
        .m_awvalid(cpu_awvalid), .m_awready(cpu_awready),
        .m_wdata(cpu_wdata), .m_wstrb(cpu_wstrb), .m_wlast(cpu_wlast),
        .m_wvalid(cpu_wvalid), .m_wready(cpu_wready),
        .m_bid(cpu_bid), .m_bresp(cpu_bresp),
        .m_bvalid(cpu_bvalid), .m_bready(cpu_bready),
        .m_arid(cpu_arid), .m_araddr(cpu_araddr), .m_arlen(cpu_arlen),
        .m_arsize(cpu_arsize), .m_arburst(cpu_arburst),
        .m_arvalid(cpu_arvalid), .m_arready(cpu_arready),
        .m_rid(cpu_rid), .m_rdata(cpu_rdata), .m_rresp(cpu_rresp),
        .m_rlast(cpu_rlast), .m_rvalid(cpu_rvalid), .m_rready(cpu_rready),

        .irq_i(irq_v), .eoi_o(), .trap_o(trap_o), .bus_err_o(bus_err_w)
    );

    // ---------------- external AXI slave wires (index 0 DMA, 1 NPU, 2 CAM0, 3 SDRAM, 4 CAM1, 5 VISION) ----------------
    wire [NUM_EXT*ID_W-1:0] ext_awid_w, ext_arid_w;
    wire [NUM_EXT*32-1:0]   ext_awaddr_w, ext_araddr_w, ext_wdata_w;
    wire [NUM_EXT*4-1:0]    ext_wstrb_w;
    wire [NUM_EXT*8-1:0]    ext_awlen_w, ext_arlen_w;
    wire [NUM_EXT*3-1:0]    ext_awsize_w, ext_arsize_w;
    wire [NUM_EXT-1:0]      ext_awvalid_w, ext_wlast_w, ext_wvalid_w, ext_bready_w;
    wire [NUM_EXT-1:0]      ext_arvalid_w, ext_rready_w;

    // slave 0 = DMA register window
    wire              cfg_awready, cfg_wready, cfg_bvalid, cfg_arready, cfg_rvalid, cfg_rlast;
    wire [ID_W-1:0]   cfg_bid, cfg_rid;
    wire [1:0]        cfg_bresp, cfg_rresp;
    wire [31:0]       cfg_rdata;

    // responses of external slaves 1..3 (index k -> external slave k+1):
    // NPU for k = 0, camera 0 interface for k = 1, error slave for k = 2
    wire [2:0]        err_awready, err_wready, err_bvalid, err_arready, err_rvalid, err_rlast;
    wire [3*ID_W-1:0] err_bid, err_rid;
    wire [3*2-1:0]    err_bresp, err_rresp;
    wire [3*32-1:0]   err_rdata;

    // camera 0 interface responses (external slave 2)
    wire              cam0_awready, cam0_wready, cam0_bvalid, cam0_arready, cam0_rvalid, cam0_rlast;
    wire [ID_W-1:0]   cam0_bid, cam0_rid;
    wire [1:0]        cam0_bresp, cam0_rresp;
    wire [31:0]       cam0_rdata;

    // camera 0 pixel stream -> ISP input 0
    wire [31:0]       cam0_str_data;
    wire              cam0_str_valid, cam0_str_last, cam0_str_ready;

    // camera 1 interface responses (external slave 4)
    wire              cam1_awready, cam1_wready, cam1_bvalid, cam1_arready, cam1_rvalid, cam1_rlast;
    wire [ID_W-1:0]   cam1_bid, cam1_rid;
    wire [1:0]        cam1_bresp, cam1_rresp;
    wire [31:0]       cam1_rdata;

    // camera 1 pixel stream -> ISP input 1
    wire [31:0]       cam1_str_data;
    wire              cam1_str_valid, cam1_str_last, cam1_str_ready;

    // ISP output stream -> DMA stream input
    wire [31:0]       isp_str_data;
    wire              isp_str_valid, isp_str_last, isp_str_ready;

    // NPU AXI master wires (bus master 2)
    wire [ID_W-1:0]   npu_awid, npu_arid;
    wire [31:0]       npu_awaddr, npu_araddr, npu_wdata;
    wire [7:0]        npu_awlen, npu_arlen;
    wire [2:0]        npu_awsize, npu_arsize;
    wire [1:0]        npu_awburst, npu_arburst;
    wire [3:0]        npu_wstrb;
    wire              npu_awvalid, npu_wlast, npu_wvalid, npu_bready;
    wire              npu_arvalid, npu_rready;

    // NPU register slave responses (external slave 1)
    wire              npuc_awready, npuc_wready, npuc_bvalid, npuc_arready, npuc_rvalid, npuc_rlast;
    wire [ID_W-1:0]   npuc_bid, npuc_rid;
    wire [1:0]        npuc_bresp, npuc_rresp;
    wire [31:0]       npuc_rdata;

    // Vision acc AXI master wires (bus master 3)
    wire [ID_W-1:0]   vis_awid, vis_arid;
    wire [31:0]       vis_awaddr, vis_araddr, vis_wdata;
    wire [7:0]        vis_awlen, vis_arlen;
    wire [2:0]        vis_awsize, vis_arsize;
    wire [1:0]        vis_awburst, vis_arburst;
    wire [3:0]        vis_wstrb;
    wire              vis_awvalid, vis_wlast, vis_wvalid, vis_bready;
    wire              vis_arvalid, vis_rready;

    // Vision acc register slave responses (external slave 5)
    wire              visc_awready, visc_wready, visc_bvalid, visc_arready, visc_rvalid, visc_rlast;
    wire [ID_W-1:0]   visc_bid, visc_rid;
    wire [1:0]        visc_bresp, visc_rresp;
    wire [31:0]       visc_rdata;

    // Debug bridge AXI master wires (bus master 4)
    wire [ID_W-1:0]   dbg_awid, dbg_arid;
    wire [31:0]       dbg_awaddr, dbg_araddr, dbg_wdata;
    wire [7:0]        dbg_awlen, dbg_arlen;
    wire [2:0]        dbg_awsize, dbg_arsize;
    wire [1:0]        dbg_awburst, dbg_arburst;
    wire [3:0]        dbg_wstrb;
    wire              dbg_awvalid, dbg_wlast, dbg_wvalid, dbg_bready;
    wire              dbg_arvalid, dbg_rready;

    // ---------------- DMA ----------------
    nexa_dma #(.ID_W(ID_W), .MAX_BEATS(16)) u_dma (
        .clk(clk), .rst_n(rst_n),

        .m_awid(dma_awid), .m_awaddr(dma_awaddr), .m_awlen(dma_awlen),
        .m_awsize(dma_awsize), .m_awburst(dma_awburst),
        .m_awvalid(dma_awvalid), .m_awready(dma_awready),
        .m_wdata(dma_wdata), .m_wstrb(dma_wstrb), .m_wlast(dma_wlast),
        .m_wvalid(dma_wvalid), .m_wready(dma_wready),
        .m_bid(dma_bid), .m_bresp(dma_bresp),
        .m_bvalid(dma_bvalid), .m_bready(dma_bready),
        .m_arid(dma_arid), .m_araddr(dma_araddr), .m_arlen(dma_arlen),
        .m_arsize(dma_arsize), .m_arburst(dma_arburst),
        .m_arvalid(dma_arvalid), .m_arready(dma_arready),
        .m_rid(dma_rid), .m_rdata(dma_rdata), .m_rresp(dma_rresp),
        .m_rlast(dma_rlast), .m_rvalid(dma_rvalid), .m_rready(dma_rready),

        .c_awid(ext_awid_w[ID_W-1:0]), .c_awaddr(ext_awaddr_w[31:0]),
        .c_awvalid(ext_awvalid_w[0]),  .c_awready(cfg_awready),
        .c_wdata(ext_wdata_w[31:0]),   .c_wstrb(ext_wstrb_w[3:0]),
        .c_wvalid(ext_wvalid_w[0]),    .c_wready(cfg_wready),
        .c_bid(cfg_bid), .c_bresp(cfg_bresp),
        .c_bvalid(cfg_bvalid),         .c_bready(ext_bready_w[0]),
        .c_arid(ext_arid_w[ID_W-1:0]), .c_araddr(ext_araddr_w[31:0]),
        .c_arvalid(ext_arvalid_w[0]),  .c_arready(cfg_arready),
        .c_rid(cfg_rid), .c_rdata(cfg_rdata), .c_rresp(cfg_rresp),
        .c_rlast(cfg_rlast), .c_rvalid(cfg_rvalid), .c_rready(ext_rready_w[0]),

        .str_tdata_i(isp_str_data), .str_tvalid_i(isp_str_valid),
        .str_tready_o(isp_str_ready), .str_tlast_i(isp_str_last),

        .irq_o(dma_irq)
    );

    // ---------------- camera 0 interface, front (external slave 2) ----------------
    nexa_cam_if #(.ID_W(ID_W), .EXP_PIX_DEF(CAM0_EXP_PIX)) u_cam0 (
        .clk(clk), .rst_n(rst_n),

        .s_awid(ext_awid_w[2*ID_W +: ID_W]), .s_awaddr(ext_awaddr_w[2*32 +: 32]),
        .s_awvalid(ext_awvalid_w[2]), .s_awready(cam0_awready),
        .s_wdata(ext_wdata_w[2*32 +: 32]), .s_wstrb(ext_wstrb_w[2*4 +: 4]),
        .s_wvalid(ext_wvalid_w[2]), .s_wready(cam0_wready),
        .s_bid(cam0_bid), .s_bresp(cam0_bresp),
        .s_bvalid(cam0_bvalid), .s_bready(ext_bready_w[2]),
        .s_arid(ext_arid_w[2*ID_W +: ID_W]), .s_araddr(ext_araddr_w[2*32 +: 32]),
        .s_arvalid(ext_arvalid_w[2]), .s_arready(cam0_arready),
        .s_rid(cam0_rid), .s_rdata(cam0_rdata), .s_rresp(cam0_rresp),
        .s_rlast(cam0_rlast), .s_rvalid(cam0_rvalid), .s_rready(ext_rready_w[2]),

        .cam_pclk_i(cam0_pclk_i), .cam_vsync_i(cam0_vsync_i),
        .cam_href_i(cam0_href_i), .cam_data_i(cam0_data_i),

        .str_tdata_o(cam0_str_data), .str_tvalid_o(cam0_str_valid),
        .str_tready_i(cam0_str_ready), .str_tlast_o(cam0_str_last),

        .irq_o(cam0_irq)
    );

    // ---------------- camera 1 interface, down (external slave 4) ----------------
    nexa_cam_if #(.ID_W(ID_W), .EXP_PIX_DEF(CAM1_EXP_PIX)) u_cam1 (
        .clk(clk), .rst_n(rst_n),

        .s_awid(ext_awid_w[4*ID_W +: ID_W]), .s_awaddr(ext_awaddr_w[4*32 +: 32]),
        .s_awvalid(ext_awvalid_w[4]), .s_awready(cam1_awready),
        .s_wdata(ext_wdata_w[4*32 +: 32]), .s_wstrb(ext_wstrb_w[4*4 +: 4]),
        .s_wvalid(ext_wvalid_w[4]), .s_wready(cam1_wready),
        .s_bid(cam1_bid), .s_bresp(cam1_bresp),
        .s_bvalid(cam1_bvalid), .s_bready(ext_bready_w[4]),
        .s_arid(ext_arid_w[4*ID_W +: ID_W]), .s_araddr(ext_araddr_w[4*32 +: 32]),
        .s_arvalid(ext_arvalid_w[4]), .s_arready(cam1_arready),
        .s_rid(cam1_rid), .s_rdata(cam1_rdata), .s_rresp(cam1_rresp),
        .s_rlast(cam1_rlast), .s_rvalid(cam1_rvalid), .s_rready(ext_rready_w[4]),

        .cam_pclk_i(cam1_pclk_i), .cam_vsync_i(cam1_vsync_i),
        .cam_href_i(cam1_href_i), .cam_data_i(cam1_data_i),

        .str_tdata_o(cam1_str_data), .str_tvalid_o(cam1_str_valid),
        .str_tready_i(cam1_str_ready), .str_tlast_o(cam1_str_last),

        .irq_o(cam1_irq)
    );

    // ---------------- NPU (bus master 2, external slave 1) ----------------
    nexa_npu_top #(.ID_W(ID_W), .LANES(8), .LANES_LOG2(3),
                   .IBUF_AW(14), .WBUF_AW(11), .BBUF_AW(3), .FIFO_AW(3)) u_npu (
        .clk(clk), .rst_n(rst_n),

        .c_awid(ext_awid_w[1*ID_W +: ID_W]), .c_awaddr(ext_awaddr_w[1*32 +: 32]),
        .c_awvalid(ext_awvalid_w[1]), .c_awready(npuc_awready),
        .c_wdata(ext_wdata_w[1*32 +: 32]), .c_wstrb(ext_wstrb_w[1*4 +: 4]),
        .c_wvalid(ext_wvalid_w[1]), .c_wready(npuc_wready),
        .c_bid(npuc_bid), .c_bresp(npuc_bresp),
        .c_bvalid(npuc_bvalid), .c_bready(ext_bready_w[1]),
        .c_arid(ext_arid_w[1*ID_W +: ID_W]), .c_araddr(ext_araddr_w[1*32 +: 32]),
        .c_arvalid(ext_arvalid_w[1]), .c_arready(npuc_arready),
        .c_rid(npuc_rid), .c_rdata(npuc_rdata), .c_rresp(npuc_rresp),
        .c_rlast(npuc_rlast), .c_rvalid(npuc_rvalid), .c_rready(ext_rready_w[1]),

        .m_awid(npu_awid), .m_awaddr(npu_awaddr), .m_awlen(npu_awlen), .m_awsize(npu_awsize),
        .m_awburst(npu_awburst), .m_awvalid(npu_awvalid), .m_awready(awready_v[2]),
        .m_wdata(npu_wdata), .m_wstrb(npu_wstrb), .m_wlast(npu_wlast),
        .m_wvalid(npu_wvalid), .m_wready(wready_v[2]),
        .m_bid(bid_v[3*ID_W-1:2*ID_W]), .m_bresp(bresp_v[5:4]),
        .m_bvalid(bvalid_v[2]), .m_bready(npu_bready),
        .m_arid(npu_arid), .m_araddr(npu_araddr), .m_arlen(npu_arlen), .m_arsize(npu_arsize),
        .m_arburst(npu_arburst), .m_arvalid(npu_arvalid), .m_arready(arready_v[2]),
        .m_rid(rid_v[3*ID_W-1:2*ID_W]), .m_rdata(rdata_v[95:64]), .m_rresp(rresp_v[5:4]),
        .m_rlast(rlast_v[2]), .m_rvalid(rvalid_v[2]), .m_rready(npu_rready),

        .irq_o(npu_irq)
    );

    // ---------------- Vision accelerator (bus master 3, external slave 5) ----------------
    nexa_vision_top #(.ID_W(ID_W)) u_vision (
        .clk(clk), .rst_n(rst_n),

        .c_awid(ext_awid_w[5*ID_W +: ID_W]), .c_awaddr(ext_awaddr_w[5*32 +: 32]),
        .c_awvalid(ext_awvalid_w[5]), .c_awready(visc_awready),
        .c_wdata(ext_wdata_w[5*32 +: 32]), .c_wstrb(ext_wstrb_w[5*4 +: 4]),
        .c_wvalid(ext_wvalid_w[5]), .c_wready(visc_wready),
        .c_bid(visc_bid), .c_bresp(visc_bresp),
        .c_bvalid(visc_bvalid), .c_bready(ext_bready_w[5]),
        .c_arid(ext_arid_w[5*ID_W +: ID_W]), .c_araddr(ext_araddr_w[5*32 +: 32]),
        .c_arvalid(ext_arvalid_w[5]), .c_arready(visc_arready),
        .c_rid(visc_rid), .c_rdata(visc_rdata), .c_rresp(visc_rresp),
        .c_rlast(visc_rlast), .c_rvalid(visc_rvalid), .c_rready(ext_rready_w[5]),

        .m_awid(vis_awid), .m_awaddr(vis_awaddr), .m_awlen(vis_awlen), .m_awsize(vis_awsize),
        .m_awburst(vis_awburst), .m_awvalid(vis_awvalid), .m_awready(awready_v[3]),
        .m_wdata(vis_wdata), .m_wstrb(vis_wstrb), .m_wlast(vis_wlast),
        .m_wvalid(vis_wvalid), .m_wready(wready_v[3]),
        .m_bid(bid_v[4*ID_W-1:3*ID_W]), .m_bresp(bresp_v[7:6]),
        .m_bvalid(bvalid_v[3]), .m_bready(vis_bready),
        .m_arid(vis_arid), .m_araddr(vis_araddr), .m_arlen(vis_arlen), .m_arsize(vis_arsize),
        .m_arburst(vis_arburst), .m_arvalid(vis_arvalid), .m_arready(arready_v[3]),
        .m_rid(rid_v[4*ID_W-1:3*ID_W]), .m_rdata(rdata_v[127:96]), .m_rresp(rresp_v[7:6]),
        .m_rlast(rlast_v[3]), .m_rvalid(rvalid_v[3]), .m_rready(vis_rready),

        .irq_o(vision_irq)
    );

    // ---------------- Debug Bridge: UART -> AXI4 Master (bus master 4) -------
    nexa_debug #(
        .ID_W(ID_W), .ADDR_W(32), .DATA_W(32),
        .CLK_HZ(CLK_HZ), .BAUD_HZ(DBG_BAUD), .BIT_DIV_RST(DBG_BIT_DIV),
        .HAS_BURST(1), .MAX_BURST(64), .HAS_CPU_CTRL(1)
    ) u_debug (
        .clk(clk), .rst_n(rst_n),
        .rxd_i(dbg_rxd_i), .txd_o(dbg_txd_o),
        .m_awid(dbg_awid), .m_awaddr(dbg_awaddr), .m_awlen(dbg_awlen),
        .m_awsize(dbg_awsize), .m_awburst(dbg_awburst),
        .m_awvalid(dbg_awvalid), .m_awready(awready_v[4]),
        .m_wdata(dbg_wdata), .m_wstrb(dbg_wstrb), .m_wlast(dbg_wlast),
        .m_wvalid(dbg_wvalid), .m_wready(wready_v[4]),
        .m_bid(bid_v[5*ID_W-1:4*ID_W]), .m_bresp(bresp_v[9:8]),
        .m_bvalid(bvalid_v[4]), .m_bready(dbg_bready),
        .m_arid(dbg_arid), .m_araddr(dbg_araddr), .m_arlen(dbg_arlen),
        .m_arsize(dbg_arsize), .m_arburst(dbg_arburst),
        .m_arvalid(dbg_arvalid), .m_arready(arready_v[4]),
        .m_rid(rid_v[5*ID_W-1:4*ID_W]), .m_rdata(rdata_v[159:128]),
        .m_rresp(rresp_v[9:8]), .m_rlast(rlast_v[4]),
        .m_rvalid(rvalid_v[4]), .m_rready(dbg_rready),
        .cpu_trapped_i(trap_o), .bus_err_i(bus_err_w),
        .cpu_halt_req_o(dbg_cpu_halt_w), .sys_rst_req_o(dbg_sys_rst_w),
        .busy_o()
    );

    // ---------------- external slaves 1..3: NPU, camera 0, or the error slave ----------------
    genvar k;
    generate
        for (k = 0; k < 3; k = k + 1) begin : g_ext
            if (k == 0) begin : g_npu
                assign err_awready[k]            = npuc_awready;
                assign err_wready[k]             = npuc_wready;
                assign err_bid[k*ID_W +: ID_W]   = npuc_bid;
                assign err_bresp[k*2 +: 2]       = npuc_bresp;
                assign err_bvalid[k]             = npuc_bvalid;
                assign err_arready[k]            = npuc_arready;
                assign err_rid[k*ID_W +: ID_W]   = npuc_rid;
                assign err_rdata[k*32 +: 32]     = npuc_rdata;
                assign err_rresp[k*2 +: 2]       = npuc_rresp;
                assign err_rlast[k]              = npuc_rlast;
                assign err_rvalid[k]             = npuc_rvalid;
            end else if (k == 1) begin : g_cam0
                assign err_awready[k]            = cam0_awready;
                assign err_wready[k]             = cam0_wready;
                assign err_bid[k*ID_W +: ID_W]   = cam0_bid;
                assign err_bresp[k*2 +: 2]       = cam0_bresp;
                assign err_bvalid[k]             = cam0_bvalid;
                assign err_arready[k]            = cam0_arready;
                assign err_rid[k*ID_W +: ID_W]   = cam0_rid;
                assign err_rdata[k*32 +: 32]     = cam0_rdata;
                assign err_rresp[k*2 +: 2]       = cam0_rresp;
                assign err_rlast[k]              = cam0_rlast;
                assign err_rvalid[k]             = cam0_rvalid;
            end else begin : g_sdram
                localparam integer SDR_INIT_W_I = (SDRAM_INIT_WAIT > 0) ? SDRAM_INIT_WAIT : (CLK_HZ / 5000);
                localparam integer SDR_T_REF_I  = (SDRAM_T_REF     > 0) ? SDRAM_T_REF     : (CLK_HZ / 128205);
                nexa_sdram #(
                    .ID_W(ID_W), .ADDR_W(32), .DATA_W(32),
                    .DQ_W(16), .BA_W(2), .ROW_W(13), .COL_W(10), .CAS_LAT(2),
                    .INIT_WAIT_CYCLES(SDR_INIT_W_I), .T_REF_CYCLES(SDR_T_REF_I),
                    .CHECK_RANGE(1), .WINDOW_BITS(30)
                ) u_sdram (
                    .clk(clk), .rst_n(rst_n),
                    .s_awid    (ext_awid_w[(k+1)*ID_W +: ID_W]),
                    .s_awaddr  (ext_awaddr_w[(k+1)*32 +: 32]),
                    .s_awlen   (ext_awlen_w[(k+1)*8 +: 8]),
                    .s_awsize  (ext_awsize_w[(k+1)*3 +: 3]),
                    .s_awvalid (ext_awvalid_w[k+1]),
                    .s_awready (err_awready[k]),
                    .s_wdata   (ext_wdata_w[(k+1)*32 +: 32]),
                    .s_wstrb   (ext_wstrb_w[(k+1)*4 +: 4]),
                    .s_wlast   (ext_wlast_w[k+1]),
                    .s_wvalid  (ext_wvalid_w[k+1]),
                    .s_wready  (err_wready[k]),
                    .s_bid     (err_bid[k*ID_W +: ID_W]),
                    .s_bresp   (err_bresp[k*2 +: 2]),
                    .s_bvalid  (err_bvalid[k]),
                    .s_bready  (ext_bready_w[k+1]),
                    .s_arid    (ext_arid_w[(k+1)*ID_W +: ID_W]),
                    .s_araddr  (ext_araddr_w[(k+1)*32 +: 32]),
                    .s_arlen   (ext_arlen_w[(k+1)*8 +: 8]),
                    .s_arsize  (ext_arsize_w[(k+1)*3 +: 3]),
                    .s_arvalid (ext_arvalid_w[k+1]),
                    .s_arready (err_arready[k]),
                    .s_rid     (err_rid[k*ID_W +: ID_W]),
                    .s_rdata   (err_rdata[k*32 +: 32]),
                    .s_rresp   (err_rresp[k*2 +: 2]),
                    .s_rlast   (err_rlast[k]),
                    .s_rvalid  (err_rvalid[k]),
                    .s_rready  (ext_rready_w[k+1]),
                    .sdram_cke_o(sdram_cke_o),
                    .sdram_cs_n_o(sdram_cs_n_o),
                    .sdram_ras_n_o(sdram_ras_n_o),
                    .sdram_cas_n_o(sdram_cas_n_o),
                    .sdram_we_n_o(sdram_we_n_o),
                    .sdram_ba_o(sdram_ba_o),
                    .sdram_addr_o(sdram_addr_o),
                    .sdram_dqm_o(sdram_dqm_o),
                    .sdram_dq_i(sdram_dq_i),
                    .sdram_dq_o(sdram_dq_o),
                    .sdram_dq_oe_o(sdram_dq_oe_o),
                    .init_done_o(sdram_init_done_o),
                    .busy_o()
                );
            end
        end
    endgenerate

    // ---------------- APB: broadcast out, responses in ----------------
    wire [31:0]          apb_paddr, apb_pwdata;
    wire [NUM_SLOTS-1:0] apb_psel;
    wire                 apb_penable, apb_pwrite;
    wire [3:0]           apb_pstrb;

    // Internal APB slots are hidden from the board, answered inside nexa_soc_min
    localparam [NUM_SLOTS-1:0] INT_SEL =
          ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_TIMER)
        | ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_PLIC)
        | ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_UART0)
        | ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_UART1)
        | ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_UART_GPS)
        | ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_SENSOR0)
        | ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_PREFILTER)
        | ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_PID)
        | ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_PWM)
        | ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_FLASH)
        | ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_RC)
        | ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_MIXER)
        | ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_FUSION)
        | ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_POSITION)
        | ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_LOOPSYNC)
        | ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_FAILSAFE)
        | ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_CRC)
        | ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_I2C)
        | ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_ADC)
        | ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_PWRCLK)
        | ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_ISP)
        | ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << `NEXA_APB_GPIOC);

    assign rst_n_o       = rst_n;
    assign apb_paddr_o   = apb_paddr;
    assign apb_psel_o    = apb_psel & ~INT_SEL;
    assign apb_penable_o = apb_penable;
    assign apb_pwrite_o  = apb_pwrite;
    assign apb_pwdata_o  = apb_pwdata;
    assign apb_pstrb_o   = apb_pstrb;

    // ---------------- Timer (APB slot NEXA_APB_TIMER): 4 x 32-bit, 16b prescaler
    wire [31:0] timer_prdata;
    wire        timer_pready, timer_pslverr;

    nexa_apb_timer #(.NUM_CH(4), .WIDTH(32), .PSC_W(16), .HAS_RELOAD(1)) u_timer (
        .clk(clk), .rst_n(rst_n),
        .psel(apb_psel[`NEXA_APB_TIMER]), .penable(apb_penable), .pwrite(apb_pwrite),
        .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
        .prdata(timer_prdata), .pready(timer_pready), .pslverr(timer_pslverr),
        .irq_o(timer_irq), .ch_irq_o(timer_ch_irq), .tc_o()
    );

    // ---------------- PLIC (APB slot NEXA_APB_PLIC): 16 sources, 1 target --------
    wire [31:0] plic_prdata;
    wire        plic_pready, plic_pslverr;
    wire        fusion_irq, pos_irq;
    wire [15:0] plic_srcs = {
        ext_irq_i[4] | adc_irq | pos_irq | gpio_irq,
        ext_irq_i[3] | fs_irq  | fusion_irq,
        ext_irq_i[2] | uart_irq[2] | i2c_irq,
        ext_irq_i[1] | uart_irq[1] | pwrclk_irq,
        ext_irq_i[0] | uart_irq[0] | flash_irq,
        vision_irq | loopsync_irq, bus_err_w, isp_irq, cam1_irq, npu_irq, cam0_irq, dma_irq, timer_ch_irq
    };

    nexa_apb_plic #(.NUM_SRC(16), .NUM_TGT(1), .PRIO_W(3), .SYNC_STAGES(PLIC_SYNC_STAGES)) u_plic (
        .clk(clk), .rst_n(rst_n),
        .psel(apb_psel[`NEXA_APB_PLIC]), .penable(apb_penable), .pwrite(apb_pwrite),
        .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
        .prdata(plic_prdata), .pready(plic_pready), .pslverr(plic_pslverr),
        .irq_src_i(plic_srcs), .eip_o(plic_irq)
    );

    // ---------------- ISP (APB slot NEXA_APB_ISP): grey, crop, box downscale ----------------
    wire [31:0]       isp_prdata;
    wire              isp_pready, isp_pslverr;

    nexa_isp_top #(.LB_AW(7), .FIFO_AW(3)) u_isp (
        .clk(clk), .rst_n(rst_n),

        .psel(apb_psel[`NEXA_APB_ISP]), .penable(apb_penable), .pwrite(apb_pwrite),
        .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
        .prdata(isp_prdata), .pready(isp_pready), .pslverr(isp_pslverr),

        .s0_tdata(cam0_str_data), .s0_tvalid(cam0_str_valid),
        .s0_tready(cam0_str_ready), .s0_tlast(cam0_str_last),
        .s1_tdata(cam1_str_data), .s1_tvalid(cam1_str_valid),
        .s1_tready(cam1_str_ready), .s1_tlast(cam1_str_last),

        .m_tdata(isp_str_data), .m_tvalid(isp_str_valid),
        .m_tready(isp_str_ready), .m_tlast(isp_str_last),

        .irq_o(isp_irq)
    );

    // ---------------- Fast Flight Control Loop: IMU -> Prefilter -> Fusion -> Position -> PID -> Mixer -> PWM --------
    wire [31:0] imu_prdata, pf_prdata, fus_prdata, pos_prdata, pid_prdata, mix_prdata, pwm_prdata;
    wire        imu_pready, pf_pready, fus_pready, pos_pready, pid_pready, mix_pready, pwm_pready;
    wire        imu_pslverr, pf_pslverr, fus_pslverr, pos_pslverr, pid_pslverr, mix_pslverr, pwm_pslverr;

    wire        imu_valid_w, imu_acc_valid_w, pf_valid_w, fus_valid_w, pid_valid_w, mix_valid_w;
    wire [47:0] imu_data_w, imu_acc_data_w, pf_data_w, fus_vel_w, fus_pos_w, pos_rate_sp_w, pid_data_w;
    wire [31:0] fus_att_w;
    wire [15:0] pos_thr_w;
    wire [63:0] mix_data_w;

    wire        rc_valid_w, rc_frame_w, rc_arm_w, rc_thr_low_w;
    wire [95:0] rc_data_w;
    wire        fs_motor_en_w;
    assign motor_en_o = fs_motor_en_w;

    nexa_imu #(.CLK_HZ(CLK_HZ), .HAS_I2C(1), .HAS_SPI(1)) u_imu (
        .clk(clk), .rst_n(rst_n),
        .psel(apb_psel[`NEXA_APB_SENSOR0]), .penable(apb_penable), .pwrite(apb_pwrite),
        .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
        .prdata(imu_prdata), .pready(imu_pready), .pslverr(imu_pslverr),
        .scl_oe_o(imu_scl_oe_o), .sda_oe_o(imu_sda_oe_o), .scl_i(imu_scl_i), .sda_i(imu_sda_i),
        .spi_sck_o(imu_spi_sck_o), .spi_mosi_o(imu_spi_mosi_o),
        .spi_cs_n_o(imu_spi_cs_n_o), .spi_miso_i(imu_spi_miso_i),
        .int_i(imu_int_i),
        .out_valid_o(imu_valid_w), .out_data_o(imu_data_w),
        .acc_valid_o(imu_acc_valid_w), .acc_data_o(imu_acc_data_w), .temp_o(), .ready_o()
    );

    nexa_prefilter #(.AXES(3), .NSEC(2)) u_prefilter (
        .clk(clk), .rst_n(rst_n),
        .psel(apb_psel[`NEXA_APB_PREFILTER]), .penable(apb_penable), .pwrite(apb_pwrite),
        .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
        .prdata(pf_prdata), .pready(pf_pready), .pslverr(pf_pslverr),
        .in_valid_i(imu_valid_w), .in_data_i(imu_data_w),
        .out_valid_o(pf_valid_w), .out_data_o(pf_data_w), .busy_o()
    );

    nexa_fusion #(.AXES(3), .FLOW_EN(1), .ATT_EN(1)) u_fusion (
        .clk(clk), .rst_n(rst_n),
        .psel(apb_psel[`NEXA_APB_FUSION]), .penable(apb_penable), .pwrite(apb_pwrite),
        .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
        .prdata(fus_prdata), .pready(fus_pready), .pslverr(fus_pslverr),
        .gyro_valid_i(pf_valid_w), .gyro_data_i(pf_data_w),
        .acc_valid_i(imu_acc_valid_w), .acc_data_i(imu_acc_data_w),
        .flow_valid_i(1'b0), .flow_data_i(32'd0),
        .alt_valid_i(1'b0), .alt_i(16'd0),
        .out_valid_o(fus_valid_w), .vel_o(fus_vel_w), .pos_o(fus_pos_w),
        .att_o(fus_att_w), .busy_o(), .irq_o(fusion_irq)
    );

    nexa_position #(.AXES(3), .RC_NCH(8), .RC_CHW(12), .HAS_Z_HOLD(1), .HAS_ATT_LOOP(1)) u_position (
        .clk(clk), .rst_n(rst_n),
        .psel(apb_psel[`NEXA_APB_POSITION]), .penable(apb_penable), .pwrite(apb_pwrite),
        .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
        .prdata(pos_prdata), .pready(pos_pready), .pslverr(pos_pslverr),
        .state_valid_i(fus_valid_w), .vel_i(fus_vel_w), .pos_i(fus_pos_w), .att_i(fus_att_w),
        .rc_valid_i(rc_valid_w), .rc_data_i(rc_data_w), .fs_action_i(fs_action_o),
        .out_valid_o(), .rate_sp_o(pos_rate_sp_w), .thr_o(pos_thr_w),
        .mode_eff_o(), .busy_o(), .irq_o(pos_irq)
    );

    nexa_pid #(.AXES(3)) u_pid (
        .clk(clk), .rst_n(rst_n),
        .psel(apb_psel[`NEXA_APB_PID]), .penable(apb_penable), .pwrite(apb_pwrite),
        .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
        .prdata(pid_prdata), .pready(pid_pready), .pslverr(pid_pslverr),
        .in_valid_i(pf_valid_w), .in_data_i(pf_data_w), .sp_ext_i(pos_rate_sp_w),
        .ihold_i(1'b0), .iclr_i(1'b0),
        .out_valid_o(pid_valid_w), .out_data_o(pid_data_w), .busy_o()
    );

    nexa_mixer #(.N_MOT(4)) u_mixer (
        .clk(clk), .rst_n(rst_n),
        .psel(apb_psel[`NEXA_APB_MIXER]), .penable(apb_penable), .pwrite(apb_pwrite),
        .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
        .prdata(mix_prdata), .pready(mix_pready), .pslverr(mix_pslverr),
        .in_valid_i(pid_valid_w), .in_data_i(pid_data_w),
        .thr_ext_i(pos_thr_w), .arm_i(fs_motor_en_w),
        .out_valid_o(mix_valid_w), .out_data_o(mix_data_w), .busy_o()
    );

    nexa_pwm #(.N_CH(4), .CLK_HZ(CLK_HZ)) u_pwm (
        .clk(clk), .rst_n(rst_n),
        .psel(apb_psel[`NEXA_APB_PWM]), .penable(apb_penable), .pwrite(apb_pwrite),
        .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
        .prdata(pwm_prdata), .pready(pwm_pready), .pslverr(pwm_pslverr),
        .in_valid_i(mix_valid_w), .in_data_i(mix_data_w), .safe_i(~fs_motor_en_w),
        .pin_o(esc_pin_o)
    );

    // ---------------- RC Receiver (APB slot NEXA_APB_RC) & Failsafe (NEXA_APB_FAILSAFE) -------
    wire [31:0] rc_prdata, fs_prdata;
    wire        rc_pready, fs_pready;
    wire        rc_pslverr, fs_pslverr;

    nexa_apb_rc #(.CLK_HZ(CLK_HZ), .NCH(8), .CH_W(12)) u_rc (
        .clk(clk), .rst_n(rst_n),
        .psel(apb_psel[`NEXA_APB_RC]), .penable(apb_penable), .pwrite(apb_pwrite),
        .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
        .prdata(rc_prdata), .pready(rc_pready), .pslverr(rc_pslverr),
        .rc_in_i(rc_in_i), .tick_ms_i(1'b0),
        .rc_valid_o(rc_valid_w), .rc_failsafe_o(), .rc_frame_o(rc_frame_w),
        .rc_arm_o(rc_arm_w), .rc_thr_low_o(rc_thr_low_w), .rc_data_o(rc_data_w)
    );

    nexa_apb_failsafe #(
        .NUM_HB(3), .NUM_FLT(4), .NUM_PREARM(4), .TICK_DIV_RST((CLK_HZ / 1000) - 1)
    ) u_failsafe (
        .clk(clk), .rst_n(rst_n), .por_n(rst_ext_n),
        .psel(apb_psel[`NEXA_APB_FAILSAFE]), .penable(apb_penable), .pwrite(apb_pwrite),
        .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
        .prdata(fs_prdata), .pready(fs_pready), .pslverr(fs_pslverr),
        .tick_i(1'b0), .tick_o(),
        .alive_i({pid_valid_w, imu_valid_w, rc_frame_w}),
        .flt_i(fs_flt_i), .prearm_i(fs_prearm_i),
        .rc_arm_i(rc_arm_w), .thr_low_i(rc_thr_low_w),
        .wdt_halt_i(1'b0), .wdt_kick_i(1'b0),
        .armed_o(), .motor_en_o(fs_motor_en_w), .arm_state_o(),
        .fs_action_o(fs_action_o), .fs_active_o(fs_active_o), .fs_kill_o(),
        .wdt_rst_req_o(wdt_rst_req_o), .irq_o(fs_irq)
    );

    // ---------------- UART Subsystem (slots UART0=5, UART1=6, UART_GPS=7) -------------------
    wire [NUM_SLOTS-1:0]    uart_pready_v, uart_pslverr_v;
    wire [NUM_SLOTS*32-1:0] uart_prdata_v;

    nexa_uart_ss #(.CLK_HZ(CLK_HZ)) u_uart_ss (
        .clk(clk), .rst_n(rst_n),
        .apb_psel_i(apb_psel), .apb_penable_i(apb_penable), .apb_pwrite_i(apb_pwrite),
        .apb_paddr_i(apb_paddr[11:0]), .apb_pwdata_i(apb_pwdata), .apb_pstrb_i(apb_pstrb),
        .apb_pready_o(uart_pready_v), .apb_pslverr_o(uart_pslverr_v), .apb_prdata_o(uart_prdata_v),
        .uart0_rxd_i(uart0_rxd_i), .uart0_txd_o(uart0_txd_o),
        .uart1_rxd_i(uart1_rxd_i), .uart1_txd_o(uart1_txd_o),
        .uart1_cts_n_i(uart1_cts_n_i), .uart1_rts_n_o(uart1_rts_n_o),
        .gps_rxd_i(gps_rxd_i), .gps_txd_o(gps_txd_o),
        .irq_o(uart_irq), .dma_rx_req_o(), .dma_tx_req_o()
    );

    // ---------------- CRC (20), I2C (21), ADC (22), PWRCLK (23), FLASH (13), LOOPSYNC (18), GPIO (25) ----
    wire [31:0] crc_prdata, i2c_prdata, adc_prdata, pwrclk_prdata, flash_prdata, lsync_prdata, gpio_prdata;
    wire        crc_pready, i2c_pready, adc_pready, pwrclk_pready, flash_pready, lsync_pready, gpio_pready;
    wire        crc_pslverr, i2c_pslverr, adc_pslverr, pwrclk_pslverr, flash_pslverr, lsync_pslverr, gpio_pslverr;
    wire [1:0]  gpio_boot_mode_w;

    nexa_apb_crc #(.FIFO_AW(1), .UNROLL(4)) u_crc (
        .clk(clk), .rst_n(rst_n),
        .psel(apb_psel[`NEXA_APB_CRC]), .penable(apb_penable), .pwrite(apb_pwrite),
        .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
        .prdata(crc_prdata), .pready(crc_pready), .pslverr(crc_pslverr)
    );

    nexa_apb_i2c #(.CLK_HZ(CLK_HZ), .FIFO_AW(3), .HAS_TMO(1), .HAS_LOOP(1)) u_i2c (
        .clk(clk), .rst_n(rst_n),
        .psel(apb_psel[`NEXA_APB_I2C]), .penable(apb_penable), .pwrite(apb_pwrite),
        .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
        .prdata(i2c_prdata), .pready(i2c_pready), .pslverr(i2c_pslverr),
        .scl_oe_o(i2c_scl_oe_o), .sda_oe_o(i2c_sda_oe_o),
        .scl_i(i2c_scl_i), .sda_i(i2c_sda_i),
        .irq_o(i2c_irq)
    );

    nexa_apb_adc #(.NUM_CH(4), .RES(12), .FIFO_AW(3)) u_adc (
        .clk(clk), .rst_n(rst_n),
        .psel(apb_psel[`NEXA_APB_ADC]), .penable(apb_penable), .pwrite(apb_pwrite),
        .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
        .prdata(adc_prdata), .pready(adc_pready), .pslverr(adc_pslverr),
        .adc_pd_o(adc_pd_o), .adc_smp_o(adc_smp_o), .adc_ch_o(adc_ch_o),
        .adc_dac_o(adc_dac_o), .adc_cmp_i(adc_cmp_i),
        .ext_trig_i(1'b0),
        .stream_vld_o(), .stream_ch_o(), .stream_data_o(),
        .irq_o(adc_irq)
    );

    nexa_apb_pwrclk #(
        .NUM_CLK(16), .NUM_PD(4), .HAS_ICG(0), .HAS_CLK_MUX(0), .HAS_PLL(1)
    ) u_pwrclk (
        .clk(clk), .rst_n(rst_n),
        .psel(apb_psel[`NEXA_APB_PWRCLK]), .penable(apb_penable), .pwrite(apb_pwrite),
        .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
        .prdata(pwrclk_prdata), .pready(pwrclk_pready), .pslverr(pwrclk_pslverr),
        .pll_clk_i(1'b0), .pll_lock_i(1'b1),
        .pll_en_o(), .pll_bypass_o(), .pll_cfg_o(),
        .sys_clk_o(), .wake_en_i(16'd0),
        .clk_en_o(clk_en_o), .gclk_o(),
        .pwr_ack_i(pwr_ack_i), .pwr_sw_o(pwr_sw_o), .pwr_iso_o(pwr_iso_o),
        .pwr_ret_o(pwr_ret_o), .pd_on_o(),
        .wdt_rst_req_i(wdt_rst_req_o), .dbg_sys_rst_i(dbg_sys_rst_w),
        .wake_evt_i(1'b0),
        .sw_rst_o(sw_rst_req_o), .sub_rst_n_o(),
        .sleep_o(pwr_sleep_o), .irq_o(pwrclk_irq)
    );

    nexa_apb_flash #(.CLK_HZ(CLK_HZ), .FIFO_AW(2), .NUM_CS(2), .HAS_LOOP(1)) u_flash (
        .clk(clk), .rst_n(rst_n),
        .psel(apb_psel[`NEXA_APB_FLASH]), .penable(apb_penable), .pwrite(apb_pwrite),
        .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
        .prdata(flash_prdata), .pready(flash_pready), .pslverr(flash_pslverr),
        .sck_o(flash_sck_o), .mosi_o(flash_mosi_o),
        .cs_n_o(flash_cs_n_o), .miso_i(flash_miso_i),
        .irq_o(flash_irq)
    );

    nexa_apb_loopsync #(
        .CLK_HZ(CLK_HZ), .NUM_SRC(2), .CNT_W(20), .LAT_W(16),
        .HAS_PROF(1), .HAS_SUB_DIV(1), .HAS_LOOP(1)
    ) u_loopsync (
        .clk(clk), .rst_n(rst_n),
        .psel(apb_psel[`NEXA_APB_LOOPSYNC]), .penable(apb_penable), .pwrite(apb_pwrite),
        .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
        .prdata(lsync_prdata), .pready(lsync_pready), .pslverr(lsync_pslverr),
        .drdy_i({imu_valid_w, imu_int_i}),
        .done_i(mix_valid_w),
        .loop_trig_o(),
        .sub_trig_o(),
        .irq_o(loopsync_irq)
    );

    nexa_apb_gpio #(
        .NUM_GPIO(16), .BOOT_W(2), .SYNC_STAGES(2),
        .BOOT_STABLE_CYCLES(4), .BOOT_TIMEOUT_CYCLES(1024)
    ) u_gpio (
        .clk(clk), .rst_n(rst_n),
        .psel(apb_psel[`NEXA_APB_GPIOC]), .penable(apb_penable), .pwrite(apb_pwrite),
        .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
        .prdata(gpio_prdata), .pready(gpio_pready), .pslverr(gpio_pslverr),
        .gpio_i(gpio_i), .gpio_o(gpio_o), .gpio_oe_o(gpio_oe_o),
        .gpio_pu_o(gpio_pu_o), .gpio_pd_o(gpio_pd_o),
        .boot_pin_i(boot_mode_i), .boot_mode_o(gpio_boot_mode_w), .boot_ready_o(),
        .irq_o(gpio_irq)
    );

    // responses seen by the bus: the board answers every slot except internal ones
    reg [NUM_SLOTS-1:0]    bus_pready_r, bus_pslverr_r;
    reg [NUM_SLOTS*32-1:0] bus_prdata_r;
    integer s_idx;

    always @* begin
        bus_pready_r  = (apb_pready_i  & ~INT_SEL) | uart_pready_v;
        bus_pslverr_r = (apb_pslverr_i & ~INT_SEL) | uart_pslverr_v;
        bus_prdata_r  = uart_prdata_v;
        for (s_idx = 0; s_idx < NUM_SLOTS; s_idx = s_idx + 1) begin
            if (!INT_SEL[s_idx]) bus_prdata_r[s_idx*32 +: 32] = apb_prdata_i[s_idx*32 +: 32];
        end

        bus_pready_r[`NEXA_APB_TIMER]     = timer_pready;
        bus_pslverr_r[`NEXA_APB_TIMER]    = timer_pslverr;
        bus_prdata_r[`NEXA_APB_TIMER*32 +: 32] = timer_prdata;

        bus_pready_r[`NEXA_APB_PLIC]      = plic_pready;
        bus_pslverr_r[`NEXA_APB_PLIC]     = plic_pslverr;
        bus_prdata_r[`NEXA_APB_PLIC*32 +: 32]  = plic_prdata;

        bus_pready_r[`NEXA_APB_ISP]       = isp_pready;
        bus_pslverr_r[`NEXA_APB_ISP]      = isp_pslverr;
        bus_prdata_r[`NEXA_APB_ISP*32 +: 32]   = isp_prdata;

        bus_pready_r[`NEXA_APB_SENSOR0]   = imu_pready;
        bus_pslverr_r[`NEXA_APB_SENSOR0]  = imu_pslverr;
        bus_prdata_r[`NEXA_APB_SENSOR0*32 +: 32] = imu_prdata;

        bus_pready_r[`NEXA_APB_PREFILTER]  = pf_pready;
        bus_pslverr_r[`NEXA_APB_PREFILTER] = pf_pslverr;
        bus_prdata_r[`NEXA_APB_PREFILTER*32 +: 32] = pf_prdata;

        bus_pready_r[`NEXA_APB_PID]       = pid_pready;
        bus_pslverr_r[`NEXA_APB_PID]      = pid_pslverr;
        bus_prdata_r[`NEXA_APB_PID*32 +: 32]   = pid_prdata;

        bus_pready_r[`NEXA_APB_PWM]       = pwm_pready;
        bus_pslverr_r[`NEXA_APB_PWM]      = pwm_pslverr;
        bus_prdata_r[`NEXA_APB_PWM*32 +: 32]   = pwm_prdata;

        bus_pready_r[`NEXA_APB_RC]        = rc_pready;
        bus_pslverr_r[`NEXA_APB_RC]       = rc_pslverr;
        bus_prdata_r[`NEXA_APB_RC*32 +: 32]    = rc_prdata;

        bus_pready_r[`NEXA_APB_MIXER]     = mix_pready;
        bus_pslverr_r[`NEXA_APB_MIXER]    = mix_pslverr;
        bus_prdata_r[`NEXA_APB_MIXER*32 +: 32] = mix_prdata;

        bus_pready_r[`NEXA_APB_FUSION]    = fus_pready;
        bus_pslverr_r[`NEXA_APB_FUSION]   = fus_pslverr;
        bus_prdata_r[`NEXA_APB_FUSION*32 +: 32] = fus_prdata;

        bus_pready_r[`NEXA_APB_POSITION]  = pos_pready;
        bus_pslverr_r[`NEXA_APB_POSITION] = pos_pslverr;
        bus_prdata_r[`NEXA_APB_POSITION*32 +: 32] = pos_prdata;

        bus_pready_r[`NEXA_APB_FAILSAFE]  = fs_pready;
        bus_pslverr_r[`NEXA_APB_FAILSAFE] = fs_pslverr;
        bus_prdata_r[`NEXA_APB_FAILSAFE*32 +: 32] = fs_prdata;

        bus_pready_r[`NEXA_APB_CRC]       = crc_pready;
        bus_pslverr_r[`NEXA_APB_CRC]      = crc_pslverr;
        bus_prdata_r[`NEXA_APB_CRC*32 +: 32]   = crc_prdata;

        bus_pready_r[`NEXA_APB_I2C]       = i2c_pready;
        bus_pslverr_r[`NEXA_APB_I2C]      = i2c_pslverr;
        bus_prdata_r[`NEXA_APB_I2C*32 +: 32]   = i2c_prdata;

        bus_pready_r[`NEXA_APB_ADC]       = adc_pready;
        bus_pslverr_r[`NEXA_APB_ADC]      = adc_pslverr;
        bus_prdata_r[`NEXA_APB_ADC*32 +: 32]   = adc_prdata;

        bus_pready_r[`NEXA_APB_PWRCLK]    = pwrclk_pready;
        bus_pslverr_r[`NEXA_APB_PWRCLK]   = pwrclk_pslverr;
        bus_prdata_r[`NEXA_APB_PWRCLK*32 +: 32] = pwrclk_prdata;

        bus_pready_r[`NEXA_APB_FLASH]     = flash_pready;
        bus_pslverr_r[`NEXA_APB_FLASH]    = flash_pslverr;
        bus_prdata_r[`NEXA_APB_FLASH*32 +: 32] = flash_prdata;

        bus_pready_r[`NEXA_APB_LOOPSYNC]  = lsync_pready;
        bus_pslverr_r[`NEXA_APB_LOOPSYNC] = lsync_pslverr;
        bus_prdata_r[`NEXA_APB_LOOPSYNC*32 +: 32] = lsync_prdata;

        bus_pready_r[`NEXA_APB_GPIOC]     = gpio_pready;
        bus_pslverr_r[`NEXA_APB_GPIOC]    = gpio_pslverr;
        bus_prdata_r[`NEXA_APB_GPIOC*32 +: 32]    = gpio_prdata;
    end

    wire [NUM_SLOTS-1:0]    bus_pready  = bus_pready_r;
    wire [NUM_SLOTS-1:0]    bus_pslverr = bus_pslverr_r;
    wire [NUM_SLOTS*32-1:0] bus_prdata  = bus_prdata_r;

    // ---------------- bus subsystem ----------------
    nexa_bus_top #(.ROM_INIT_FILE(ROM_INIT_FILE)) u_bus (
        .clk(clk), .rst_n(rst_n),

        // masters: {DEBUG, VISION, NPU, DMA, CPU}
        .s_awid   ({dbg_awid, vis_awid, npu_awid, dma_awid, cpu_awid}),
        .s_awaddr ({dbg_awaddr, vis_awaddr, npu_awaddr, dma_awaddr, cpu_awaddr}),
        .s_awlen  ({dbg_awlen, vis_awlen, npu_awlen, dma_awlen, cpu_awlen}),
        .s_awsize ({dbg_awsize, vis_awsize, npu_awsize, dma_awsize, cpu_awsize}),
        .s_awburst({dbg_awburst, vis_awburst, npu_awburst, dma_awburst, cpu_awburst}),
        .s_awvalid({dbg_awvalid, vis_awvalid, npu_awvalid, dma_awvalid, cpu_awvalid}),
        .s_awready(awready_v),

        .s_wdata  ({dbg_wdata, vis_wdata, npu_wdata, dma_wdata, cpu_wdata}),
        .s_wstrb  ({dbg_wstrb, vis_wstrb, npu_wstrb, dma_wstrb, cpu_wstrb}),
        .s_wlast  ({dbg_wlast, vis_wlast, npu_wlast, dma_wlast, cpu_wlast}),
        .s_wvalid ({dbg_wvalid, vis_wvalid, npu_wvalid, dma_wvalid, cpu_wvalid}),
        .s_wready (wready_v),

        .s_bid    (bid_v),
        .s_bresp  (bresp_v),
        .s_bvalid (bvalid_v),
        .s_bready ({dbg_bready, vis_bready, npu_bready, dma_bready, cpu_bready}),

        .s_arid   ({dbg_arid, vis_arid, npu_arid, dma_arid, cpu_arid}),
        .s_araddr ({dbg_araddr, vis_araddr, npu_araddr, dma_araddr, cpu_araddr}),
        .s_arlen  ({dbg_arlen, vis_arlen, npu_arlen, dma_arlen, cpu_arlen}),
        .s_arsize ({dbg_arsize, vis_arsize, npu_arsize, dma_arsize, cpu_arsize}),
        .s_arburst({dbg_arburst, vis_arburst, npu_arburst, dma_arburst, cpu_arburst}),
        .s_arvalid({dbg_arvalid, vis_arvalid, npu_arvalid, dma_arvalid, cpu_arvalid}),
        .s_arready(arready_v),

        .s_rid    (rid_v),
        .s_rdata  (rdata_v),
        .s_rresp  (rresp_v),
        .s_rlast  (rlast_v),
        .s_rvalid (rvalid_v),
        .s_rready ({dbg_rready, vis_rready, npu_rready, dma_rready, cpu_rready}),

        // external AXI slaves: 0 = DMA cfg, 1 = NPU cfg, 2 = camera 0, 3 = SDRAM, 4 = camera 1, 5 = VISION cfg
        .ext_awid(ext_awid_w), .ext_awaddr(ext_awaddr_w), .ext_awlen(ext_awlen_w), .ext_awsize(ext_awsize_w), .ext_awburst(),
        .ext_awvalid(ext_awvalid_w), .ext_awready({visc_awready, cam1_awready, err_awready, cfg_awready}),
        .ext_wdata(ext_wdata_w), .ext_wstrb(ext_wstrb_w), .ext_wlast(ext_wlast_w),
        .ext_wvalid(ext_wvalid_w), .ext_wready({visc_wready, cam1_wready, err_wready, cfg_wready}),
        .ext_bid({visc_bid, cam1_bid, err_bid, cfg_bid}), .ext_bresp({visc_bresp, cam1_bresp, err_bresp, cfg_bresp}),
        .ext_bvalid({visc_bvalid, cam1_bvalid, err_bvalid, cfg_bvalid}), .ext_bready(ext_bready_w),
        .ext_arid(ext_arid_w), .ext_araddr(ext_araddr_w), .ext_arlen(ext_arlen_w), .ext_arsize(ext_arsize_w), .ext_arburst(),
        .ext_arvalid(ext_arvalid_w), .ext_arready({visc_arready, cam1_arready, err_arready, cfg_arready}),
        .ext_rid({visc_rid, cam1_rid, err_rid, cfg_rid}), .ext_rdata({visc_rdata, cam1_rdata, err_rdata, cfg_rdata}),
        .ext_rresp({visc_rresp, cam1_rresp, err_rresp, cfg_rresp}), .ext_rlast({visc_rlast, cam1_rlast, err_rlast, cfg_rlast}),
        .ext_rvalid({visc_rvalid, cam1_rvalid, err_rvalid, cfg_rvalid}), .ext_rready(ext_rready_w),

        // external APB slots
        .apb_paddr(apb_paddr), .apb_psel(apb_psel), .apb_penable(apb_penable),
        .apb_pwrite(apb_pwrite), .apb_pwdata(apb_pwdata), .apb_pstrb(apb_pstrb),
        .apb_pready_i (bus_pready),
        .apb_pslverr_i(bus_pslverr),
        .apb_prdata_i (bus_prdata),

        .boot_mode_i(gpio_boot_mode_w)
    );

endmodule
