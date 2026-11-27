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
//  Version     : 1.6
//  Notes       : - Master vector order in nexa_bus_top is {NPU, DMA, CPU}.
//                  CPU = lowest field, DMA = middle, NPU = highest.
//                - External AXI slaves: 0 = DMA registers (0x2000_0000),
//                  1 = NPU registers (0x2001_0000), 2 = camera IF (0x2002_0000),
//                  3 = DDR (error slave). Error slaves answer DECERR and
//                  never hang the bus; replace each one when its block exists.
//                - DMA interrupt -> PicoRV32 irq[3], camera -> irq[4],
//                  NPU -> irq[5] (all masked by default).
//                - The camera pixel stream feeds the DMA stream input. With
//                  DMA.CTRL.STREAM = 1 and CAM.CTRL.SRC = 1 a frame goes
//                  straight into memory; with CAM.CTRL.SRC = 0 the CPU reads it
//                  through the camera DATA register.
//                - cam_pclk_i is asynchronous to clk (the camera IF has its own
//                  reset synchroniser and clock-domain crossing).
//                - APB slots 1..31 are exported. The integrator (board top or
//                  testbench) must answer EVERY slot marked in NEXA_APB_SLOT_EN:
//                  PREADY=1, PSLVERR=0, PRDATA=0 where no peripheral exists.
//                  rst_n_o is the synchronised reset for those peripherals.
//------------------------------------------------------------------------------
`timescale 1ns/1ps
`include "nexa_addr_map.vh"

module nexa_soc_min #(
    parameter ROM_INIT_FILE = "soc/fw/build/test_bus.hex",
    parameter CAM_EXP_PIX   = 76800            // expected pixels per camera frame
) (
    input  wire        clk,
    input  wire        rst_ext_n,
    input  wire [1:0]  boot_mode_i,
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
    // DVP camera pins
    input  wire        cam_pclk_i,
    input  wire        cam_vsync_i,
    input  wire        cam_href_i,
    input  wire [7:0]  cam_data_i
);

    localparam ID_W      = 4;
    localparam NUM_SLOTS = `NEXA_APB_NUM_SLOTS;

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

    // ---------------- bus-side master vectors (3 masters) ----------------
    wire [2:0]          awready_v, wready_v, bvalid_v, arready_v, rvalid_v, rlast_v;
    wire [3*ID_W-1:0]   bid_v, rid_v;
    wire [3*2-1:0]      bresp_v, rresp_v;
    wire [3*32-1:0]     rdata_v;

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
    wire cam_irq, npu_irq;
    wire [31:0] irq_v = {26'd0, npu_irq, cam_irq, dma_irq, 3'b000};

    nexa_cpu_top #(.ID_W(ID_W)) u_cpu (
        .clk(clk), .rst_n(rst_n),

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

        .irq_i(irq_v), .eoi_o(), .trap_o(trap_o), .bus_err_o(bus_err_o)
    );

    // ---------------- external AXI slave wires (index 0 DMA, 1 NPU, 2 CAM, 3 DDR) ----------------
    wire [4*ID_W-1:0] ext_awid_w, ext_arid_w;
    wire [4*32-1:0]   ext_awaddr_w, ext_araddr_w, ext_wdata_w;
    wire [4*4-1:0]    ext_wstrb_w;
    wire [4*8-1:0]    ext_arlen_w;
    wire [3:0]        ext_awvalid_w, ext_wlast_w, ext_wvalid_w, ext_bready_w;
    wire [3:0]        ext_arvalid_w, ext_rready_w;

    // slave 0 = DMA register window
    wire              cfg_awready, cfg_wready, cfg_bvalid, cfg_arready, cfg_rvalid, cfg_rlast;
    wire [ID_W-1:0]   cfg_bid, cfg_rid;
    wire [1:0]        cfg_bresp, cfg_rresp;
    wire [31:0]       cfg_rdata;

    // responses of external slaves 1..3 (index k -> external slave k+1):
    // NPU for k = 0, camera interface for k = 1, error slave for k = 2
    wire [2:0]        err_awready, err_wready, err_bvalid, err_arready, err_rvalid, err_rlast;
    wire [3*ID_W-1:0] err_bid, err_rid;
    wire [3*2-1:0]    err_bresp, err_rresp;
    wire [3*32-1:0]   err_rdata;

    // camera interface responses (external slave 2)
    wire              cam_awready, cam_wready, cam_bvalid, cam_arready, cam_rvalid, cam_rlast;
    wire [ID_W-1:0]   cam_bid, cam_rid;
    wire [1:0]        cam_bresp, cam_rresp;
    wire [31:0]       cam_rdata;
    
    // camera pixel stream -> DMA stream input
    wire [31:0]       cam_str_data;
    wire              cam_str_valid, cam_str_last, cam_str_ready;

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
        
        .str_tdata_i(cam_str_data), .str_tvalid_i(cam_str_valid),
        .str_tready_o(cam_str_ready), .str_tlast_i(cam_str_last),

        .irq_o(dma_irq)
    );

    // ---------------- camera interface (external slave 2) ----------------
    nexa_cam_if #(.ID_W(ID_W), .EXP_PIX_DEF(CAM_EXP_PIX)) u_cam (
        .clk(clk), .rst_n(rst_n),

        .s_awid(ext_awid_w[2*ID_W +: ID_W]), .s_awaddr(ext_awaddr_w[2*32 +: 32]),
        .s_awvalid(ext_awvalid_w[2]), .s_awready(cam_awready),
        .s_wdata(ext_wdata_w[2*32 +: 32]), .s_wstrb(ext_wstrb_w[2*4 +: 4]),
        .s_wvalid(ext_wvalid_w[2]), .s_wready(cam_wready),
        .s_bid(cam_bid), .s_bresp(cam_bresp),
        .s_bvalid(cam_bvalid), .s_bready(ext_bready_w[2]),
        .s_arid(ext_arid_w[2*ID_W +: ID_W]), .s_araddr(ext_araddr_w[2*32 +: 32]),
        .s_arvalid(ext_arvalid_w[2]), .s_arready(cam_arready),
        .s_rid(cam_rid), .s_rdata(cam_rdata), .s_rresp(cam_rresp),
        .s_rlast(cam_rlast), .s_rvalid(cam_rvalid), .s_rready(ext_rready_w[2]),

        .cam_pclk_i(cam_pclk_i), .cam_vsync_i(cam_vsync_i),
        .cam_href_i(cam_href_i), .cam_data_i(cam_data_i),

        .str_tdata_o(cam_str_data), .str_tvalid_o(cam_str_valid),
        .str_tready_i(cam_str_ready), .str_tlast_o(cam_str_last),

        .irq_o(cam_irq)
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

    // ---------------- external slaves 1..3: error slave, or the camera ----------------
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
            end else if (k == 1) begin : g_cam
                assign err_awready[k]            = cam_awready;
                assign err_wready[k]             = cam_wready;
                assign err_bid[k*ID_W +: ID_W]   = cam_bid;
                assign err_bresp[k*2 +: 2]       = cam_bresp;
                assign err_bvalid[k]             = cam_bvalid;
                assign err_arready[k]            = cam_arready;
                assign err_rid[k*ID_W +: ID_W]   = cam_rid;
                assign err_rdata[k*32 +: 32]     = cam_rdata;
                assign err_rresp[k*2 +: 2]       = cam_rresp;
                assign err_rlast[k]              = cam_rlast;
                assign err_rvalid[k]             = cam_rvalid;
            end else begin : g_err
                nexa_axi_err_slave #(.ID_W(ID_W), .DATA_W(32)) u_err (
                    .clk(clk), .rst_n(rst_n),

                    .awid    (ext_awid_w[(k+1)*ID_W +: ID_W]),
                    .awvalid (ext_awvalid_w[k+1]),
                    .awready (err_awready[k]),
                    .wvalid  (ext_wvalid_w[k+1]),
                    .wlast   (ext_wlast_w[k+1]),
                    .wready  (err_wready[k]),
                    .bid     (err_bid[k*ID_W +: ID_W]),
                    .bresp   (err_bresp[k*2 +: 2]),
                    .bvalid  (err_bvalid[k]),
                    .bready  (ext_bready_w[k+1]),

                    .arid    (ext_arid_w[(k+1)*ID_W +: ID_W]),
                    .arlen   (ext_arlen_w[(k+1)*8 +: 8]),
                    .arvalid (ext_arvalid_w[k+1]),
                    .arready (err_arready[k]),
                    .rid     (err_rid[k*ID_W +: ID_W]),
                    .rdata   (err_rdata[k*32 +: 32]),
                    .rresp   (err_rresp[k*2 +: 2]),
                    .rlast   (err_rlast[k]),
                    .rvalid  (err_rvalid[k]),
                    .rready  (ext_rready_w[k+1])
                );
            end
        end
    endgenerate

    // ---------------- APB: broadcast out, responses in ----------------
    wire [31:0]          apb_paddr, apb_pwdata;
    wire [NUM_SLOTS-1:0] apb_psel;
    wire                 apb_penable, apb_pwrite;
    wire [3:0]           apb_pstrb;

    assign rst_n_o       = rst_n;
    assign apb_paddr_o   = apb_paddr;
    assign apb_psel_o    = apb_psel;
    assign apb_penable_o = apb_penable;
    assign apb_pwrite_o  = apb_pwrite;
    assign apb_pwdata_o  = apb_pwdata;
    assign apb_pstrb_o   = apb_pstrb;

    // ---------------- bus subsystem ----------------
    nexa_bus_top #(.ROM_INIT_FILE(ROM_INIT_FILE)) u_bus (
        .clk(clk), .rst_n(rst_n),

        // masters: {NPU, DMA, CPU}
        .s_awid   ({npu_awid, dma_awid, cpu_awid}),
        .s_awaddr ({npu_awaddr, dma_awaddr, cpu_awaddr}),
        .s_awlen  ({npu_awlen, dma_awlen, cpu_awlen}),
        .s_awsize ({npu_awsize, dma_awsize, cpu_awsize}),
        .s_awburst({npu_awburst, dma_awburst, cpu_awburst}),
        .s_awvalid({npu_awvalid, dma_awvalid, cpu_awvalid}),
        .s_awready(awready_v),

        .s_wdata  ({npu_wdata, dma_wdata, cpu_wdata}),
        .s_wstrb  ({npu_wstrb, dma_wstrb, cpu_wstrb}),
        .s_wlast  ({npu_wlast, dma_wlast, cpu_wlast}),
        .s_wvalid ({npu_wvalid, dma_wvalid, cpu_wvalid}),
        .s_wready (wready_v),

        .s_bid    (bid_v),
        .s_bresp  (bresp_v),
        .s_bvalid (bvalid_v),
        .s_bready ({npu_bready, dma_bready, cpu_bready}),

        .s_arid   ({npu_arid, dma_arid, cpu_arid}),
        .s_araddr ({npu_araddr, dma_araddr, cpu_araddr}),
        .s_arlen  ({npu_arlen, dma_arlen, cpu_arlen}),
        .s_arsize ({npu_arsize, dma_arsize, cpu_arsize}),
        .s_arburst({npu_arburst, dma_arburst, cpu_arburst}),
        .s_arvalid({npu_arvalid, dma_arvalid, cpu_arvalid}),
        .s_arready(arready_v),

        .s_rid    (rid_v),
        .s_rdata  (rdata_v),
        .s_rresp  (rresp_v),
        .s_rlast  (rlast_v),
        .s_rvalid (rvalid_v),
        .s_rready ({npu_rready, dma_rready, cpu_rready}),

        // external AXI slaves: 0 = DMA cfg, 1 = NPU cfg, 2 = camera, 3 = error
        .ext_awid(ext_awid_w), .ext_awaddr(ext_awaddr_w), .ext_awlen(), .ext_awsize(), .ext_awburst(),
        .ext_awvalid(ext_awvalid_w), .ext_awready({err_awready, cfg_awready}),
        .ext_wdata(ext_wdata_w), .ext_wstrb(ext_wstrb_w), .ext_wlast(ext_wlast_w),
        .ext_wvalid(ext_wvalid_w), .ext_wready({err_wready, cfg_wready}),
        .ext_bid({err_bid, cfg_bid}), .ext_bresp({err_bresp, cfg_bresp}),
        .ext_bvalid({err_bvalid, cfg_bvalid}), .ext_bready(ext_bready_w),
        .ext_arid(ext_arid_w), .ext_araddr(ext_araddr_w), .ext_arlen(ext_arlen_w), .ext_arsize(), .ext_arburst(),
        .ext_arvalid(ext_arvalid_w), .ext_arready({err_arready, cfg_arready}),
        .ext_rid({err_rid, cfg_rid}), .ext_rdata({err_rdata, cfg_rdata}),
        .ext_rresp({err_rresp, cfg_rresp}), .ext_rlast({err_rlast, cfg_rlast}),
        .ext_rvalid({err_rvalid, cfg_rvalid}), .ext_rready(ext_rready_w),

        // external APB slots
        .apb_paddr(apb_paddr), .apb_psel(apb_psel), .apb_penable(apb_penable),
        .apb_pwrite(apb_pwrite), .apb_pwdata(apb_pwdata), .apb_pstrb(apb_pstrb),
        .apb_pready_i (apb_pready_i),
        .apb_pslverr_i(apb_pslverr_i),
        .apb_prdata_i (apb_prdata_i),

        .boot_mode_i(boot_mode_i)
    );

endmodule
