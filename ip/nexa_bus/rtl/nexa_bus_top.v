//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_bus_top.v
//  Module      : nexa_bus_top
//  Description : NEXA-SoC bus subsystem: AXI4 crossbar + Boot ROM + SRAM +
//                AXI-to-APB bridge + APB mux + SYSCTRL (APB slot 0).
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.3
//  Notes       : Master / slave indices, counts and the crossbar tables live in
//                nexa_addr_map.vh (`NEXA_M_*, `NEXA_S_*, `NEXA_AXI_*).
//                Masters (s_*)    : 0 CPU, 1 DMA, 2 NPU
//                Xbar slaves      : 0 BOOTROM, 1 SRAM, 2 DMA cfg, 3 NPU cfg,
//                                   4 CAM cfg, 5 APB bridge, 6 DDR
//                External slaves  : ext_* index 0 DMA, 1 NPU, 2 CAM, 3 DDR
//                                   (`NEXA_AXI_EXT_MAP)
//                Boot ROM = nexa_boot_rom, SRAM = nexa_axi_sram; both answer
//                SLVERR for addresses inside their window but beyond the
//                physical memory.
//                APB              : psel[i] -> slot i; slot 0 = SYSCTRL is
//                                   internal (apb_*_i bit 0 is ignored).
//                CPU glue (PicoRV32 AXI-Lite) must tie: ID=0, LEN=0,
//                SIZE=3'b010, BURST=2'b01, WLAST=1.
//                DMA/NPU/CAM cfg slaves are reached by the CPU only and must
//                accept single-beat transfers (CONN blocks burst masters).
//------------------------------------------------------------------------------
`timescale 1ns/1ps
`include "nexa_addr_map.vh"

module nexa_bus_top #(
    parameter ADDR_W         = 32,
    parameter DATA_W         = 32,
    parameter ID_W           = 4,
    parameter NUM_M          = `NEXA_AXI_NUM_M,     // must match the CONN table
    parameter NUM_EXT        = `NEXA_AXI_NUM_EXT,   // must match NEXA_AXI_EXT_MAP
    parameter NUM_SLOTS      = `NEXA_APB_NUM_SLOTS,
    parameter ROM_ADDR_BITS  = `NEXA_ROM_ADDR_BITS,
    parameter SRAM_ADDR_BITS = `NEXA_SRAM_ADDR_BITS,
    parameter ROM_INIT_FILE  = "boot.hex"
) (
    input  wire                                    clk,
    input  wire                                    rst_n,

    // ================= AXI masters: index = `NEXA_M_* =================
    input  wire [NUM_M*ID_W-1:0]                   s_awid,
    input  wire [NUM_M*ADDR_W-1:0]                 s_awaddr,
    input  wire [NUM_M*8-1:0]                      s_awlen,
    input  wire [NUM_M*3-1:0]                      s_awsize,
    input  wire [NUM_M*2-1:0]                      s_awburst,
    input  wire [NUM_M-1:0]                        s_awvalid,
    output wire [NUM_M-1:0]                        s_awready,
    input  wire [NUM_M*DATA_W-1:0]                 s_wdata,
    input  wire [NUM_M*(DATA_W/8)-1:0]             s_wstrb,
    input  wire [NUM_M-1:0]                        s_wlast,
    input  wire [NUM_M-1:0]                        s_wvalid,
    output wire [NUM_M-1:0]                        s_wready,
    output wire [NUM_M*ID_W-1:0]                   s_bid,
    output wire [NUM_M*2-1:0]                      s_bresp,
    output wire [NUM_M-1:0]                        s_bvalid,
    input  wire [NUM_M-1:0]                        s_bready,
    input  wire [NUM_M*ID_W-1:0]                   s_arid,
    input  wire [NUM_M*ADDR_W-1:0]                 s_araddr,
    input  wire [NUM_M*8-1:0]                      s_arlen,
    input  wire [NUM_M*3-1:0]                      s_arsize,
    input  wire [NUM_M*2-1:0]                      s_arburst,
    input  wire [NUM_M-1:0]                        s_arvalid,
    output wire [NUM_M-1:0]                        s_arready,
    output wire [NUM_M*ID_W-1:0]                   s_rid,
    output wire [NUM_M*DATA_W-1:0]                 s_rdata,
    output wire [NUM_M*2-1:0]                      s_rresp,
    output wire [NUM_M-1:0]                        s_rlast,
    output wire [NUM_M-1:0]                        s_rvalid,
    input  wire [NUM_M-1:0]                        s_rready,

    // ======= external AXI slaves: index = field of `NEXA_AXI_EXT_MAP =======
    output wire [NUM_EXT*ID_W-1:0]                 ext_awid,
    output wire [NUM_EXT*ADDR_W-1:0]               ext_awaddr,
    output wire [NUM_EXT*8-1:0]                    ext_awlen,
    output wire [NUM_EXT*3-1:0]                    ext_awsize,
    output wire [NUM_EXT*2-1:0]                    ext_awburst,
    output wire [NUM_EXT-1:0]                      ext_awvalid,
    input  wire [NUM_EXT-1:0]                      ext_awready,
    output wire [NUM_EXT*DATA_W-1:0]               ext_wdata,
    output wire [NUM_EXT*(DATA_W/8)-1:0]           ext_wstrb,
    output wire [NUM_EXT-1:0]                      ext_wlast,
    output wire [NUM_EXT-1:0]                      ext_wvalid,
    input  wire [NUM_EXT-1:0]                      ext_wready,
    input  wire [NUM_EXT*ID_W-1:0]                 ext_bid,
    input  wire [NUM_EXT*2-1:0]                    ext_bresp,
    input  wire [NUM_EXT-1:0]                      ext_bvalid,
    output wire [NUM_EXT-1:0]                      ext_bready,
    output wire [NUM_EXT*ID_W-1:0]                 ext_arid,
    output wire [NUM_EXT*ADDR_W-1:0]               ext_araddr,
    output wire [NUM_EXT*8-1:0]                    ext_arlen,
    output wire [NUM_EXT*3-1:0]                    ext_arsize,
    output wire [NUM_EXT*2-1:0]                    ext_arburst,
    output wire [NUM_EXT-1:0]                      ext_arvalid,
    input  wire [NUM_EXT-1:0]                      ext_arready,
    input  wire [NUM_EXT*ID_W-1:0]                 ext_rid,
    input  wire [NUM_EXT*DATA_W-1:0]               ext_rdata,
    input  wire [NUM_EXT*2-1:0]                    ext_rresp,
    input  wire [NUM_EXT-1:0]                      ext_rlast,
    input  wire [NUM_EXT-1:0]                      ext_rvalid,
    output wire [NUM_EXT-1:0]                      ext_rready,

    // ================= APB master side (slots 1..31 external) =================
    output wire [ADDR_W-1:0]                       apb_paddr,
    output wire [NUM_SLOTS-1:0]                    apb_psel,
    output wire                                    apb_penable,
    output wire                                    apb_pwrite,
    output wire [DATA_W-1:0]                       apb_pwdata,
    output wire [DATA_W/8-1:0]                     apb_pstrb,
    input  wire [NUM_SLOTS-1:0]                    apb_pready_i,
    input  wire [NUM_SLOTS-1:0]                    apb_pslverr_i,
    input  wire [NUM_SLOTS*DATA_W-1:0]             apb_prdata_i,

    // ================= status =================
    input  wire [1:0]                              boot_mode_i
);

    localparam NUM_S = `NEXA_AXI_NUM_S;
    localparam S_ROM  = `NEXA_S_ROM,  S_SRAM = `NEXA_S_SRAM, S_DMA = `NEXA_S_DMA,
               S_NPU  = `NEXA_S_NPU,  S_CAM  = `NEXA_S_CAM,  S_APB = `NEXA_S_APB,
               S_DDR  = `NEXA_S_DDR;
    localparam [NUM_EXT*32-1:0] EXT_MAP = `NEXA_AXI_EXT_MAP;

    // synthesis translate_off
    initial begin
        if (NUM_M   != `NEXA_AXI_NUM_M)
            $display("nexa_bus_top: NUM_M differs from nexa_addr_map.vh (CONN table)");
        if (NUM_EXT != `NEXA_AXI_NUM_EXT)
            $display("nexa_bus_top: NUM_EXT differs from nexa_addr_map.vh (EXT_MAP)");
    end
    // synthesis translate_on

    // ------------------------------------------------------------------
    // Crossbar slave-side buses
    // ------------------------------------------------------------------
    wire [NUM_S*ID_W-1:0]        xm_awid;
    wire [NUM_S*ADDR_W-1:0]      xm_awaddr;
    wire [NUM_S*8-1:0]           xm_awlen;
    wire [NUM_S*3-1:0]           xm_awsize;
    wire [NUM_S*2-1:0]           xm_awburst;
    wire [NUM_S-1:0]             xm_awvalid;
    wire [NUM_S-1:0]             xm_awready;
    wire [NUM_S*DATA_W-1:0]      xm_wdata;
    wire [NUM_S*(DATA_W/8)-1:0]  xm_wstrb;
    wire [NUM_S-1:0]             xm_wlast;
    wire [NUM_S-1:0]             xm_wvalid;
    wire [NUM_S-1:0]             xm_wready;
    wire [NUM_S*ID_W-1:0]        xm_bid;
    wire [NUM_S*2-1:0]           xm_bresp;
    wire [NUM_S-1:0]             xm_bvalid;
    wire [NUM_S-1:0]             xm_bready;
    wire [NUM_S*ID_W-1:0]        xm_arid;
    wire [NUM_S*ADDR_W-1:0]      xm_araddr;
    wire [NUM_S*8-1:0]           xm_arlen;
    wire [NUM_S*3-1:0]           xm_arsize;
    wire [NUM_S*2-1:0]           xm_arburst;
    wire [NUM_S-1:0]             xm_arvalid;
    wire [NUM_S-1:0]             xm_arready;
    wire [NUM_S*ID_W-1:0]        xm_rid;
    wire [NUM_S*DATA_W-1:0]      xm_rdata;
    wire [NUM_S*2-1:0]           xm_rresp;
    wire [NUM_S-1:0]             xm_rlast;
    wire [NUM_S-1:0]             xm_rvalid;
    wire [NUM_S-1:0]             xm_rready;

    nexa_axi_xbar #(
        .NUM_M (NUM_M), .NUM_S (NUM_S),
        .ADDR_W(ADDR_W), .DATA_W(DATA_W), .ID_W(ID_W)
    ) u_xbar (
        .clk(clk), .rst_n(rst_n),

        .s_awid(s_awid), .s_awaddr(s_awaddr), .s_awlen(s_awlen),
        .s_awsize(s_awsize), .s_awburst(s_awburst),
        .s_awvalid(s_awvalid), .s_awready(s_awready),
        .s_wdata(s_wdata), .s_wstrb(s_wstrb), .s_wlast(s_wlast),
        .s_wvalid(s_wvalid), .s_wready(s_wready),
        .s_bid(s_bid), .s_bresp(s_bresp),
        .s_bvalid(s_bvalid), .s_bready(s_bready),
        .s_arid(s_arid), .s_araddr(s_araddr), .s_arlen(s_arlen),
        .s_arsize(s_arsize), .s_arburst(s_arburst),
        .s_arvalid(s_arvalid), .s_arready(s_arready),
        .s_rid(s_rid), .s_rdata(s_rdata), .s_rresp(s_rresp),
        .s_rlast(s_rlast), .s_rvalid(s_rvalid), .s_rready(s_rready),

        .m_awid(xm_awid), .m_awaddr(xm_awaddr), .m_awlen(xm_awlen),
        .m_awsize(xm_awsize), .m_awburst(xm_awburst),
        .m_awvalid(xm_awvalid), .m_awready(xm_awready),
        .m_wdata(xm_wdata), .m_wstrb(xm_wstrb), .m_wlast(xm_wlast),
        .m_wvalid(xm_wvalid), .m_wready(xm_wready),
        .m_bid(xm_bid), .m_bresp(xm_bresp),
        .m_bvalid(xm_bvalid), .m_bready(xm_bready),
        .m_arid(xm_arid), .m_araddr(xm_araddr), .m_arlen(xm_arlen),
        .m_arsize(xm_arsize), .m_arburst(xm_arburst),
        .m_arvalid(xm_arvalid), .m_arready(xm_arready),
        .m_rid(xm_rid), .m_rdata(xm_rdata), .m_rresp(xm_rresp),
        .m_rlast(xm_rlast), .m_rvalid(xm_rvalid), .m_rready(xm_rready)
    );

    // ------------------------------------------------------------------
    // Helper macro: connect one xbar slave slot to a full AXI4 slave
    // ------------------------------------------------------------------
`define NEXA_CONN_AXI_SLV(S) \
        .s_awid   (xm_awid   [(S)*ID_W   +: ID_W]),   \
        .s_awaddr (xm_awaddr [(S)*ADDR_W +: ADDR_W]), \
        .s_awlen  (xm_awlen  [(S)*8      +: 8]),      \
        .s_awsize (xm_awsize [(S)*3      +: 3]),      \
        .s_awvalid(xm_awvalid[(S)]),                  \
        .s_awready(xm_awready[(S)]),                  \
        .s_wdata  (xm_wdata  [(S)*DATA_W +: DATA_W]), \
        .s_wstrb  (xm_wstrb  [(S)*(DATA_W/8) +: DATA_W/8]), \
        .s_wlast  (xm_wlast  [(S)]),                  \
        .s_wvalid (xm_wvalid [(S)]),                  \
        .s_wready (xm_wready [(S)]),                  \
        .s_bid    (xm_bid    [(S)*ID_W   +: ID_W]),   \
        .s_bresp  (xm_bresp  [(S)*2      +: 2]),      \
        .s_bvalid (xm_bvalid [(S)]),                  \
        .s_bready (xm_bready [(S)]),                  \
        .s_arid   (xm_arid   [(S)*ID_W   +: ID_W]),   \
        .s_araddr (xm_araddr [(S)*ADDR_W +: ADDR_W]), \
        .s_arlen  (xm_arlen  [(S)*8      +: 8]),      \
        .s_arsize (xm_arsize [(S)*3      +: 3]),      \
        .s_arvalid(xm_arvalid[(S)]),                  \
        .s_arready(xm_arready[(S)]),                  \
        .s_rid    (xm_rid    [(S)*ID_W   +: ID_W]),   \
        .s_rdata  (xm_rdata  [(S)*DATA_W +: DATA_W]), \
        .s_rresp  (xm_rresp  [(S)*2      +: 2]),      \
        .s_rlast  (xm_rlast  [(S)]),                  \
        .s_rvalid (xm_rvalid [(S)]),                  \
        .s_rready (xm_rready [(S)])

    // Slave 0: Boot ROM (read-only, SLVERR beyond the physical ROM)
    nexa_boot_rom #(
        .ADDR_W(ADDR_W), .DATA_W(DATA_W), .ID_W(ID_W),
        .ROM_ADDR_BITS(ROM_ADDR_BITS), .WINDOW_BITS(`NEXA_ROM_WINDOW_BITS),
        .INIT_FILE(ROM_INIT_FILE)
    ) u_bootrom (
        .clk(clk), .rst_n(rst_n),
        `NEXA_CONN_AXI_SLV(S_ROM)
    );

    // Slave 1: on-chip SRAM (SLVERR beyond the physical SRAM)
    nexa_axi_sram #(
        .ADDR_W(ADDR_W), .DATA_W(DATA_W), .ID_W(ID_W),
        .ADDR_BITS(SRAM_ADDR_BITS), .READ_ONLY(0), .INIT_FILE(""),
        .CHECK_RANGE(1), .WINDOW_BITS(`NEXA_SRAM_WINDOW_BITS)
    ) u_sram (
        .clk(clk), .rst_n(rst_n),
        `NEXA_CONN_AXI_SLV(S_SRAM)
    );

`undef NEXA_CONN_AXI_SLV

    // External AXI ports (slaves listed in NEXA_AXI_EXT_MAP)
    genvar e;
    generate
        for (e = 0; e < NUM_EXT; e = e + 1) begin : g_ext
            localparam S = EXT_MAP[e*32 +: 32];

            assign ext_awid   [e*ID_W   +: ID_W]   = xm_awid   [S*ID_W   +: ID_W];
            assign ext_awaddr [e*ADDR_W +: ADDR_W] = xm_awaddr [S*ADDR_W +: ADDR_W];
            assign ext_awlen  [e*8      +: 8]      = xm_awlen  [S*8      +: 8];
            assign ext_awsize [e*3      +: 3]      = xm_awsize [S*3      +: 3];
            assign ext_awburst[e*2      +: 2]      = xm_awburst[S*2      +: 2];
            assign ext_awvalid[e]                  = xm_awvalid[S];
            assign xm_awready [S]                  = ext_awready[e];

            assign ext_wdata  [e*DATA_W +: DATA_W] = xm_wdata  [S*DATA_W +: DATA_W];
            assign ext_wstrb  [e*(DATA_W/8) +: DATA_W/8] = xm_wstrb[S*(DATA_W/8) +: DATA_W/8];
            assign ext_wlast  [e]                  = xm_wlast  [S];
            assign ext_wvalid [e]                  = xm_wvalid [S];
            assign xm_wready  [S]                  = ext_wready[e];

            assign xm_bid     [S*ID_W   +: ID_W]   = ext_bid   [e*ID_W   +: ID_W];
            assign xm_bresp   [S*2      +: 2]      = ext_bresp [e*2      +: 2];
            assign xm_bvalid  [S]                  = ext_bvalid[e];
            assign ext_bready [e]                  = xm_bready [S];

            assign ext_arid   [e*ID_W   +: ID_W]   = xm_arid   [S*ID_W   +: ID_W];
            assign ext_araddr [e*ADDR_W +: ADDR_W] = xm_araddr [S*ADDR_W +: ADDR_W];
            assign ext_arlen  [e*8      +: 8]      = xm_arlen  [S*8      +: 8];
            assign ext_arsize [e*3      +: 3]      = xm_arsize [S*3      +: 3];
            assign ext_arburst[e*2      +: 2]      = xm_arburst[S*2      +: 2];
            assign ext_arvalid[e]                  = xm_arvalid[S];
            assign xm_arready [S]                  = ext_arready[e];

            assign xm_rid     [S*ID_W   +: ID_W]   = ext_rid   [e*ID_W   +: ID_W];
            assign xm_rdata   [S*DATA_W +: DATA_W] = ext_rdata [e*DATA_W +: DATA_W];
            assign xm_rresp   [S*2      +: 2]      = ext_rresp [e*2      +: 2];
            assign xm_rlast   [S]                  = ext_rlast [e];
            assign xm_rvalid  [S]                  = ext_rvalid[e];
            assign ext_rready [e]                  = xm_rready [S];
        end
    endgenerate

    // Slave 5: AXI -> APB bridge
    wire [ADDR_W-1:0]    b_paddr;
    wire [NUM_SLOTS-1:0] b_psel;
    wire                 b_penable;
    wire                 b_pwrite;
    wire [DATA_W-1:0]    b_pwdata;
    wire [DATA_W/8-1:0]  b_pstrb;
    wire                 m_pready;
    wire                 m_pslverr;
    wire [DATA_W-1:0]    m_prdata;

    nexa_axi2apb_bridge #(
        .ADDR_W(ADDR_W), .DATA_W(DATA_W), .ID_W(ID_W),
        .NUM_SLOTS(NUM_SLOTS), .SLOT_W(`NEXA_APB_SLOT_W)
    ) u_bridge (
        .clk(clk), .rst_n(rst_n),

        .s_awid   (xm_awid   [S_APB*ID_W   +: ID_W]),
        .s_awaddr (xm_awaddr [S_APB*ADDR_W +: ADDR_W]),
        .s_awvalid(xm_awvalid[S_APB]),
        .s_awready(xm_awready[S_APB]),
        .s_wdata  (xm_wdata  [S_APB*DATA_W +: DATA_W]),
        .s_wstrb  (xm_wstrb  [S_APB*(DATA_W/8) +: DATA_W/8]),
        .s_wvalid (xm_wvalid [S_APB]),
        .s_wready (xm_wready [S_APB]),
        .s_bid    (xm_bid    [S_APB*ID_W   +: ID_W]),
        .s_bresp  (xm_bresp  [S_APB*2      +: 2]),
        .s_bvalid (xm_bvalid [S_APB]),
        .s_bready (xm_bready [S_APB]),
        .s_arid   (xm_arid   [S_APB*ID_W   +: ID_W]),
        .s_araddr (xm_araddr [S_APB*ADDR_W +: ADDR_W]),
        .s_arvalid(xm_arvalid[S_APB]),
        .s_arready(xm_arready[S_APB]),
        .s_rid    (xm_rid    [S_APB*ID_W   +: ID_W]),
        .s_rdata  (xm_rdata  [S_APB*DATA_W +: DATA_W]),
        .s_rresp  (xm_rresp  [S_APB*2      +: 2]),
        .s_rlast  (xm_rlast  [S_APB]),
        .s_rvalid (xm_rvalid [S_APB]),
        .s_rready (xm_rready [S_APB]),

        .paddr  (b_paddr),
        .psel   (b_psel),
        .penable(b_penable),
        .pwrite (b_pwrite),
        .pwdata (b_pwdata),
        .pstrb  (b_pstrb),
        .pready (m_pready),
        .pslverr(m_pslverr),
        .prdata (m_prdata)
    );

    // broadcast to external APB slots
    assign apb_paddr   = b_paddr;
    assign apb_psel    = b_psel;
    assign apb_penable = b_penable;
    assign apb_pwrite  = b_pwrite;
    assign apb_pwdata  = b_pwdata;
    assign apb_pstrb   = b_pstrb;

    // APB slot 0: SYSCTRL (internal)
    wire [DATA_W-1:0] sys_prdata;
    wire              sys_pready;
    wire              sys_pslverr;

    nexa_apb_sysctrl u_sysctrl (
        .clk(clk), .rst_n(rst_n),
        .psel   (b_psel[`NEXA_APB_SYSCTRL]),
        .penable(b_penable),
        .pwrite (b_pwrite),
        .paddr  (b_paddr[11:0]),
        .pwdata (b_pwdata),
        .pstrb  (b_pstrb),
        .prdata (sys_prdata),
        .pready (sys_pready),
        .pslverr(sys_pslverr),
        .boot_mode_i(boot_mode_i)
    );

    // APB response mux: slot 0 internal, slots 1.. external
    wire [NUM_SLOTS-1:0]        pready_v  = {apb_pready_i [NUM_SLOTS-1:1], sys_pready};
    wire [NUM_SLOTS-1:0]        pslverr_v = {apb_pslverr_i[NUM_SLOTS-1:1], sys_pslverr};
    wire [NUM_SLOTS*DATA_W-1:0] prdata_v  = {apb_prdata_i [NUM_SLOTS*DATA_W-1:DATA_W], sys_prdata};

    nexa_apb_mux #(
        .NUM_SLOTS(NUM_SLOTS), .DATA_W(DATA_W)
    ) u_apb_mux (
        .psel     (b_psel),
        .pready_i (pready_v),
        .pslverr_i(pslverr_v),
        .prdata_i (prdata_v),
        .pready_o (m_pready),
        .pslverr_o(m_pslverr),
        .prdata_o (m_prdata)
    );

endmodule
