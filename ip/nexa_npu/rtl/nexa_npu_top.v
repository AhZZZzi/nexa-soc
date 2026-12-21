//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_npu_top.v
//  Module      : nexa_npu_top
//  Description : INT8 convolution accelerator. AXI4 register slave (c_*),
//                AXI4 master (m_*) that loads the layer data from memory and
//                stores the results, and an interrupt.
//                Computes one layer at a time: 3x3 (or 1x1) kernel, stride 1,
//                no padding, any CIN, COUT a multiple of LANES, followed by
//                bias, requantisation (arithmetic shift with rounding), ReLU
//                and saturation to INT8, with an optional fused 2x2 max-pool.
//                See nexa_npu_ctrl for the register map and the memory
//                layouts.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.1
//  Parameters  : LANES       output channels computed in parallel (4, 8, 16...)
//                LANES_LOG2  log2(LANES)
//                IBUF_AW     input buffer size, 2**IBUF_AW bytes
//                WBUF_AW     weight buffer, 2**WBUF_AW taps (entries)
//                BBUF_AW     bias buffer, 2**BBUF_AW groups (COUT <= LANES * 2**BBUF_AW)
//                FIFO_AW     result FIFO, 2**FIFO_AW words
//                LB_AW       max-pool line buffer, 2**LB_AW pooled pixels per row
//  Notes       : - Master slot 2 of nexa_bus_top and external slave 1
//                  (0x2001_0000) are reserved for this block.
//                - Limits: input map (H*W*CIN) <= 2**IBUF_AW bytes, weights
//                  (COUT/LANES)*9*CIN <= 2**WBUF_AW taps. A layer that does not
//                  fit is rejected with ERR (tile it in software).
//                - Throughput: 1 tap (one activation x LANES weights) per clock
//                  = LANES MACs per clock, 9*CIN clocks per output pixel and
//                  group of LANES channels.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_npu_top #(
    parameter ID_W         = 4,
    parameter LANES        = 8,
    parameter LANES_LOG2   = 3,
    parameter IBUF_AW      = 14,
    parameter WBUF_AW      = 11,
    parameter BBUF_AW      = 3,
    parameter FIFO_AW      = 3,
    parameter LB_AW        = 7,
    parameter MAX_RD_BURST = 64,
    parameter MAX_WR_BURST = 32
) (
    input  wire                 clk,
    input  wire                 rst_n,

    // ---------------- AXI4 register slave ----------------
    input  wire [ID_W-1:0]      c_awid,
    input  wire [31:0]          c_awaddr,
    input  wire                 c_awvalid,
    output wire                 c_awready,
    input  wire [31:0]          c_wdata,
    input  wire [3:0]           c_wstrb,
    input  wire                 c_wvalid,
    output wire                 c_wready,
    output wire [ID_W-1:0]      c_bid,
    output wire [1:0]           c_bresp,
    output wire                 c_bvalid,
    input  wire                 c_bready,
    input  wire [ID_W-1:0]      c_arid,
    input  wire [31:0]          c_araddr,
    input  wire                 c_arvalid,
    output wire                 c_arready,
    output wire [ID_W-1:0]      c_rid,
    output wire [31:0]          c_rdata,
    output wire [1:0]           c_rresp,
    output wire                 c_rlast,
    output wire                 c_rvalid,
    input  wire                 c_rready,

    // ---------------- AXI4 master (data) ----------------
    output wire [ID_W-1:0]      m_awid,
    output wire [31:0]          m_awaddr,
    output wire [7:0]           m_awlen,
    output wire [2:0]           m_awsize,
    output wire [1:0]           m_awburst,
    output wire                 m_awvalid,
    input  wire                 m_awready,
    output wire [31:0]          m_wdata,
    output wire [3:0]           m_wstrb,
    output wire                 m_wlast,
    output wire                 m_wvalid,
    input  wire                 m_wready,
    input  wire [ID_W-1:0]      m_bid,
    input  wire [1:0]           m_bresp,
    input  wire                 m_bvalid,
    output wire                 m_bready,
    output wire [ID_W-1:0]      m_arid,
    output wire [31:0]          m_araddr,
    output wire [7:0]           m_arlen,
    output wire [2:0]           m_arsize,
    output wire [1:0]           m_arburst,
    output wire                 m_arvalid,
    input  wire                 m_arready,
    input  wire [ID_W-1:0]      m_rid,
    input  wire [31:0]          m_rdata,
    input  wire [1:0]           m_rresp,
    input  wire                 m_rlast,
    input  wire                 m_rvalid,
    output wire                 m_rready,

    output wire                 irq_o
);

    localparam FIFO_DEPTH = 1 << FIFO_AW;
    localparam RD_W       = (IBUF_AW > 18) ? (IBUF_AW + 1) : 19;

    // controller <-> AXI master
    wire             rd_start, rd_valid, rd_done;
    wire [31:0]      rd_addr, rd_data;
    wire [RD_W-1:0]  rd_words;
    wire             st_start, st_busy, axi_err, axi_clr;
    wire [31:0]      st_addr;
    wire [15:0]      st_stride;

    // controller <-> core
    wire [31:0]          ld_wdata;
    wire                 ibuf_we;
    wire [IBUF_AW-3:0]   ibuf_waddr;
    wire [LANES/4-1:0]   wbuf_we;
    wire [WBUF_AW-1:0]   wbuf_waddr;
    wire [LANES-1:0]     bbuf_we;
    wire [BBUF_AW-1:0]   bbuf_waddr;
    wire                 iss_valid, iss_first, iss_last;
    wire [IBUF_AW-1:0]   iss_iaddr;
    wire [WBUF_AW-1:0]   iss_waddr;
    wire                 bias_rd;
    wire [BBUF_AW-1:0]   bias_raddr;
    wire [4:0]           shift;
    wire                 relu;
    wire                 pool_en, pool_clr, res_drop;
    wire [7:0]           pool_ow;

    // core -> AXI master (results)
    wire                 res_valid, res_ready;
    wire [LANES*8-1:0]   res_data;
    wire [FIFO_AW:0]     res_count;

    nexa_npu_ctrl #(
        .ID_W(ID_W), .LANES(LANES), .LANES_LOG2(LANES_LOG2),
        .IBUF_AW(IBUF_AW), .WBUF_AW(WBUF_AW), .BBUF_AW(BBUF_AW),
        .FIFO_DEPTH(FIFO_DEPTH), .LB_AW(LB_AW), .RD_W(RD_W)
    ) u_ctrl (
        .clk(clk), .rst_n(rst_n),
        .s_awid(c_awid), .s_awaddr(c_awaddr), .s_awvalid(c_awvalid), .s_awready(c_awready),
        .s_wdata(c_wdata), .s_wstrb(c_wstrb), .s_wvalid(c_wvalid), .s_wready(c_wready),
        .s_bid(c_bid), .s_bresp(c_bresp), .s_bvalid(c_bvalid), .s_bready(c_bready),
        .s_arid(c_arid), .s_araddr(c_araddr), .s_arvalid(c_arvalid), .s_arready(c_arready),
        .s_rid(c_rid), .s_rdata(c_rdata), .s_rresp(c_rresp), .s_rlast(c_rlast),
        .s_rvalid(c_rvalid), .s_rready(c_rready),

        .rd_start_o(rd_start), .rd_addr_o(rd_addr), .rd_words_o(rd_words),
        .rd_valid_i(rd_valid), .rd_data_i(rd_data), .rd_done_i(rd_done),
        .st_start_o(st_start), .st_addr_o(st_addr), .st_stride_o(st_stride),
        .st_busy_i(st_busy), .axi_err_i(axi_err), .axi_clr_o(axi_clr),
        .res_pop_i(res_valid & res_ready), .res_drop_i(res_drop),

        .ld_wdata_o(ld_wdata), .ibuf_we_o(ibuf_we), .ibuf_waddr_o(ibuf_waddr),
        .wbuf_we_o(wbuf_we), .wbuf_waddr_o(wbuf_waddr),
        .bbuf_we_o(bbuf_we), .bbuf_waddr_o(bbuf_waddr),

        .iss_valid_o(iss_valid), .iss_first_o(iss_first), .iss_last_o(iss_last),
        .iss_iaddr_o(iss_iaddr), .iss_waddr_o(iss_waddr),
        .bias_rd_o(bias_rd), .bias_raddr_o(bias_raddr),
        .shift_o(shift), .relu_o(relu),
        .pool_en_o(pool_en), .pool_ow_o(pool_ow), .pool_clr_o(pool_clr),

        .irq_o(irq_o)
    );

    nexa_npu_core #(
        .LANES(LANES), .IBUF_AW(IBUF_AW), .WBUF_AW(WBUF_AW),
        .BBUF_AW(BBUF_AW), .FIFO_AW(FIFO_AW), .LB_AW(LB_AW)
    ) u_core (
        .clk(clk), .rst_n(rst_n),
        .ld_wdata_i(ld_wdata), .ibuf_we_i(ibuf_we), .ibuf_waddr_i(ibuf_waddr),
        .wbuf_we_i(wbuf_we), .wbuf_waddr_i(wbuf_waddr),
        .bbuf_we_i(bbuf_we), .bbuf_waddr_i(bbuf_waddr),
        .iss_valid_i(iss_valid), .iss_first_i(iss_first), .iss_last_i(iss_last),
        .iss_iaddr_i(iss_iaddr), .iss_waddr_i(iss_waddr),
        .bias_rd_i(bias_rd), .bias_raddr_i(bias_raddr),
        .shift_i(shift), .relu_i(relu),
        .pool_en_i(pool_en), .pool_ow_i(pool_ow), .pool_clr_i(pool_clr),
        .res_drop_o(res_drop),
        .res_valid_o(res_valid), .res_ready_i(res_ready), .res_data_o(res_data),
        .res_count_o(res_count)
    );

    nexa_npu_axi_m #(
        .ID_W(ID_W), .LANES(LANES), .FIFO_AW(FIFO_AW), .RD_W(RD_W),
        .MAX_RD_BURST(MAX_RD_BURST), .MAX_WR_BURST(MAX_WR_BURST)
    ) u_axi (
        .clk(clk), .rst_n(rst_n),
        .m_awid(m_awid), .m_awaddr(m_awaddr), .m_awlen(m_awlen), .m_awsize(m_awsize),
        .m_awburst(m_awburst), .m_awvalid(m_awvalid), .m_awready(m_awready),
        .m_wdata(m_wdata), .m_wstrb(m_wstrb), .m_wlast(m_wlast),
        .m_wvalid(m_wvalid), .m_wready(m_wready),
        .m_bid(m_bid), .m_bresp(m_bresp), .m_bvalid(m_bvalid), .m_bready(m_bready),
        .m_arid(m_arid), .m_araddr(m_araddr), .m_arlen(m_arlen), .m_arsize(m_arsize),
        .m_arburst(m_arburst), .m_arvalid(m_arvalid), .m_arready(m_arready),
        .m_rid(m_rid), .m_rdata(m_rdata), .m_rresp(m_rresp), .m_rlast(m_rlast),
        .m_rvalid(m_rvalid), .m_rready(m_rready),

        .rd_start_i(rd_start), .rd_addr_i(rd_addr), .rd_words_i(rd_words),
        .rd_valid_o(rd_valid), .rd_data_o(rd_data), .rd_busy_o(), .rd_done_o(rd_done),

        .st_start_i(st_start), .st_addr_i(st_addr), .st_stride_i(st_stride),
        .res_valid_i(res_valid), .res_ready_o(res_ready), .res_data_i(res_data),
        .res_count_i(res_count), .st_busy_o(st_busy),

        .clr_err_i(axi_clr), .err_o(axi_err)
    );

endmodule
