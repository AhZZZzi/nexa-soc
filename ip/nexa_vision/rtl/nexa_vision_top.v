//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_vision_top.v
//  Module      : nexa_vision_top
//  Description : Expandable, vendor-independent Vision Accelerator (Optical
//                Flow + Landing Marker Detector).
//                - AXI4 register slave (via nexa_axi_regif)
//                - AXI4 read-burst master (via nexa_vision_axi_m)
//                - Shared sequential multiplier & divider across engines
//                - Parameterized frame width (COORD_W), patch/search bounds
//                  (MAX_PW/MAX_PH/MAX_SR), and generate-time feature enables
//                  (HAS_FLOW, HAS_MARKER, HAS_SUBPIX, HAS_MARKER_ROI).
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 2.0
//  Registers   : (word offsets from VISION_BASE = 0x2004_0000)
//                0x00 CTRL          [0] START (W1S)  [1] IRQ_EN
//                                   [3:2] MODE (0=Flow, 1=Marker, 2=Both)
//                0x04 STATUS        [0] BUSY (RO)  [1] DONE (W1C)  [2] ERR (W1C)
//                                   [3] FLOW_VALID (RO)  [4] MARKER_FOUND (RO)
//                                   [5] SUBPIX_X_OK (RO) [6] SUBPIX_Y_OK (RO)
//                0x08 PREV_ADDR     previous grayscale frame (word aligned)
//                0x0C CUR_ADDR      current  grayscale frame (word aligned)
//                0x10 FRAME_DIM     [COORD_W-1:0] W (%4==0)  [16+COORD_W-1:16] H
//                0x14 FLOW_ROI      [COORD_W-1:0] ROI_X    [16+COORD_W-1:16] ROI_Y
//                0x18 FLOW_CFG      [5:0] PW  [13:8] PH  [19:16] SR
//                0x1C MARKER_CFG    [7:0] THRESH  [8] POLARITY  [9] BAND_EN
//                                   [31:16] MIN_AREA
//                0x20 FLOW_RES      RO: [15:0] DX (s16)  [31:16] DY (s16)
//                0x24 FLOW_SAD      RO: [23:0] min SAD score
//                0x28 MARKER_CENT   RO: [COORD_W-1:0] CX  [16+COORD_W-1:16] CY
//                0x2C MARKER_AREA   RO: [23:0] matched pixel count
//                0x30 MARKER_BBOX_X RO: [COORD_W-1:0] XMIN [16+COORD_W-1:16] XMAX
//                0x34 MARKER_BBOX_Y RO: [COORD_W-1:0] YMIN [16+COORD_W-1:16] YMAX
//                0x38 INFO          RO: [7:0] MAX_PW [15:8] MAX_PH [23:16] MAX_SR
//                                       [24] FLOW [25] MARKER [26] SUBPIX [27] ROI
//                                       [31:28] VERSION (0x2)
//                0x3C CYCLES        RO: clock cycles of last run
//                0x40 FLOW_SUB      RO: [15:0] DX_Q8_4 (s16)  [31:16] DY_Q8_4 (s16)
//                0x44 MARKER_ROI_XY RW: [COORD_W-1:0] ROI_X [16+COORD_W-1:16] ROI_Y
//                0x48 MARKER_ROI_WH RW: [COORD_W-1:0] ROI_W [16+COORD_W-1:16] ROI_H (0=full)
//                0x4C MARKER_CFG2   RW: [7:0] THRESH2 (upper bound if BAND_EN=1)
//                0x50 MARKER_STAT   RO: [7:0] MIN_PIX  [15:8] MAX_PIX
//  Notes       : Pure IEEE 1364-2001 Verilog, zero vendor primitives/latches,
//                zero combinational I/O feedthroughs, OpenLane P&R ready.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_vision_top #(
    parameter ID_W           = 4,
    parameter ADDR_W         = 32,
    parameter REG_AW         = 16,
    parameter MAX_BEATS      = 16,
    parameter COORD_W        = 12,               // frame coordinates width (8..15)
    parameter MAX_PW         = 16,               // max flow patch width  (4..48)
    parameter MAX_PH         = 16,               // max flow patch height (4..48)
    parameter MAX_SR         = 6,                // max search radius     (1..12)
    parameter HAS_FLOW       = 1,
    parameter HAS_MARKER     = 1,
    parameter HAS_SUBPIX     = 1,                // Q8.4 subpixel flow (needs HAS_FLOW)
    parameter HAS_MARKER_ROI = 1                 // marker ROI + band-pass (needs HAS_MARKER)
) (
    input  wire                clk,
    input  wire                rst_n,

    // ---------------- AXI4 register slave (CPU cfg) ----------------
    input  wire [ID_W-1:0]     c_awid,
    input  wire [ADDR_W-1:0]   c_awaddr,
    input  wire                c_awvalid,
    output wire                c_awready,
    input  wire [31:0]         c_wdata,
    input  wire [3:0]          c_wstrb,
    input  wire                c_wvalid,
    output wire                c_wready,
    output wire [ID_W-1:0]     c_bid,
    output wire [1:0]          c_bresp,
    output wire                c_bvalid,
    input  wire                c_bready,
    input  wire [ID_W-1:0]     c_arid,
    input  wire [ADDR_W-1:0]   c_araddr,
    input  wire                c_arvalid,
    output wire                c_arready,
    output wire [ID_W-1:0]     c_rid,
    output wire [31:0]         c_rdata,
    output wire [1:0]          c_rresp,
    output wire                c_rlast,
    output wire                c_rvalid,
    input  wire                c_rready,

    // ---------------- AXI4 master (SRAM / DDR) ----------------
    output wire [ID_W-1:0]     m_awid,
    output wire [ADDR_W-1:0]   m_awaddr,
    output wire [7:0]          m_awlen,
    output wire [2:0]          m_awsize,
    output wire [1:0]          m_awburst,
    output wire                m_awvalid,
    input  wire                m_awready,
    output wire [31:0]         m_wdata,
    output wire [3:0]          m_wstrb,
    output wire                m_wlast,
    output wire                m_wvalid,
    input  wire                m_wready,
    input  wire [ID_W-1:0]     m_bid,
    input  wire [1:0]          m_bresp,
    input  wire                m_bvalid,
    output wire                m_bready,
    output wire [ID_W-1:0]     m_arid,
    output wire [ADDR_W-1:0]   m_araddr,
    output wire [7:0]          m_arlen,
    output wire [2:0]          m_arsize,
    output wire [1:0]          m_arburst,
    output wire                m_arvalid,
    input  wire                m_arready,
    input  wire [ID_W-1:0]     m_rid,
    input  wire [31:0]         m_rdata,
    input  wire [1:0]          m_rresp,
    input  wire                m_rlast,
    input  wire                m_rvalid,
    output wire                m_rready,

    output wire                irq_o
);

    // Portable IEEE 1364-2001 address width computation
    function integer min_aw;
        input integer depth;
        integer v;
        begin
            v = depth - 1;
            min_aw = 0;
            while (v > 0) begin
                v = v >> 1;
                min_aw = min_aw + 1;
            end
            if (min_aw < 1) min_aw = 1;
        end
    endfunction

    localparam PATCH_AW  = min_aw(MAX_PW * MAX_PH);
    localparam SEARCH_AW = min_aw((MAX_PW + 2 * MAX_SR) * (MAX_PH + 2 * MAX_SR));
    localparam PW_W      = 6;
    localparam SR_W      = 4;
    localparam AREA_W    = 24;
    localparam SAD_W     = 24;
    localparam DIV_N_W   = (2 * COORD_W + 8 > 32) ? (2 * COORD_W + 8) : 32;
    localparam DIV_D_W   = AREA_W;

    localparam [REG_AW-3:0] A_CTRL          = 'h000,
                            A_STATUS        = 'h001,
                            A_PREV_ADDR     = 'h002,
                            A_CUR_ADDR      = 'h003,
                            A_FRAME_DIM     = 'h004,
                            A_FLOW_ROI      = 'h005,
                            A_FLOW_CFG      = 'h006,
                            A_MARKER_CFG    = 'h007,
                            A_FLOW_RES      = 'h008,
                            A_FLOW_SAD      = 'h009,
                            A_MARKER_CENT   = 'h00A,
                            A_MARKER_AREA   = 'h00B,
                            A_MARKER_BBOX_X = 'h00C,
                            A_MARKER_BBOX_Y = 'h00D,
                            A_INFO          = 'h00E,
                            A_CYCLES        = 'h00F,
                            A_FLOW_SUB      = 'h010,
                            A_MARKER_ROI_XY = 'h011,
                            A_MARKER_ROI_WH = 'h012,
                            A_MARKER_CFG2   = 'h013,
                            A_MARKER_STAT   = 'h014;

    localparam [1:0] MODE_FLOW   = 2'd0,
                     MODE_MARKER = 2'd1,
                     MODE_BOTH   = 2'd2;

    localparam [1:0] S_IDLE   = 2'd0,
                     S_FLOW   = 2'd1,
                     S_MARKER = 2'd2;

    // ---------------- register slave front-end ----------------
    wire              reg_wr, reg_rd, reg_pwrite;
    wire [REG_AW-1:0] reg_addr;
    wire [31:0]       reg_wdata;
    wire [3:0]        reg_wstrb;
    reg  [31:0]       reg_rdata;
    reg               reg_err;

    nexa_axi_regif #(.ADDR_W(ADDR_W), .ID_W(ID_W), .REG_AW(REG_AW)) u_cfg (
        .clk(clk), .rst_n(rst_n),
        .s_awid(c_awid), .s_awaddr(c_awaddr), .s_awvalid(c_awvalid), .s_awready(c_awready),
        .s_wdata(c_wdata), .s_wstrb(c_wstrb), .s_wvalid(c_wvalid), .s_wready(c_wready),
        .s_bid(c_bid), .s_bresp(c_bresp), .s_bvalid(c_bvalid), .s_bready(c_bready),
        .s_arid(c_arid), .s_araddr(c_araddr), .s_arvalid(c_arvalid), .s_arready(c_arready),
        .s_rid(c_rid), .s_rdata(c_rdata), .s_rresp(c_rresp), .s_rlast(c_rlast),
        .s_rvalid(c_rvalid), .s_rready(c_rready),
        .reg_wr(reg_wr), .reg_rd(reg_rd), .reg_pwrite(reg_pwrite),
        .reg_addr(reg_addr), .reg_wdata(reg_wdata), .reg_wstrb(reg_wstrb),
        .reg_rdata(reg_rdata), .reg_err(reg_err)
    );

    wire [REG_AW-3:0] widx = reg_addr[REG_AW-1:2];

    function [31:0] merge_wstrb;
        input [31:0] old;
        input [31:0] nw;
        input [3:0]  st;
        begin
            merge_wstrb = { st[3] ? nw[31:24] : old[31:24],
                            st[2] ? nw[23:16] : old[23:16],
                            st[1] ? nw[15:8]  : old[15:8],
                            st[0] ? nw[7:0]   : old[7:0] };
        end
    endfunction

    // ---------------- control & configuration registers ----------------
    reg [1:0]        state_q;
    reg              irq_en_q, done_q, err_q, flow_valid_q, marker_done_q;
    reg [1:0]        mode_q;
    reg [ADDR_W-1:0] prev_addr_q, cur_addr_q;
    reg [31:0]       frame_dim_q, flow_roi_q, flow_cfg_q, marker_cfg_q;
    reg [31:0]       marker_roi_xy_q, marker_roi_wh_q, marker_cfg2_q;
    reg [31:0]       cycles_q;

    wire [COORD_W-1:0] w_w      = frame_dim_q[COORD_W-1:0];
    wire [COORD_W-1:0] h_w      = frame_dim_q[16 +: COORD_W];
    wire [COORD_W-1:0] roi_x_w  = flow_roi_q[COORD_W-1:0];
    wire [COORD_W-1:0] roi_y_w  = flow_roi_q[16 +: COORD_W];
    wire [PW_W-1:0]    pw_w     = flow_cfg_q[PW_W-1:0];
    wire [PW_W-1:0]    ph_w     = flow_cfg_q[8 +: PW_W];
    wire [SR_W-1:0]    sr_w     = flow_cfg_q[16 +: SR_W];
    wire [7:0]         thr_w    = marker_cfg_q[7:0];
    wire               pol_w    = marker_cfg_q[8];
    wire               band_w   = marker_cfg_q[9];
    wire [15:0]        min_a_w  = marker_cfg_q[31:16];
    wire [COORD_W-1:0] mroi_x_w = marker_roi_xy_q[COORD_W-1:0];
    wire [COORD_W-1:0] mroi_y_w = marker_roi_xy_q[16 +: COORD_W];
    wire [COORD_W-1:0] mroi_w_w = marker_roi_wh_q[COORD_W-1:0];
    wire [COORD_W-1:0] mroi_h_w = marker_roi_wh_q[16 +: COORD_W];
    wire [7:0]         thr2_w   = marker_cfg2_q[7:0];

    wire [1:0] ctrl_mode_eff = (reg_wr && (widx == A_CTRL) && reg_wstrb[0]) ?
                               reg_wdata[3:2] : mode_q;

    wire flow_en_w   = (ctrl_mode_eff == MODE_FLOW)   || (ctrl_mode_eff == MODE_BOTH);
    wire marker_en_w = (ctrl_mode_eff == MODE_MARKER) || (ctrl_mode_eff == MODE_BOTH);

    wire mode_bad = (ctrl_mode_eff == 2'd3) ||
                    ((HAS_FLOW   == 0) && flow_en_w) ||
                    ((HAS_MARKER == 0) && marker_en_w);

    wire frame_bad = (cur_addr_q[1:0] != 2'b00) ||
                     (w_w < {{(COORD_W-3){1'b0}}, 3'd4}) ||
                     (w_w[1:0] != 2'b00) ||
                     (h_w == {COORD_W{1'b0}});

    wire [COORD_W:0] roi_end_x = {1'b0, roi_x_w} + {{(COORD_W+1-PW_W){1'b0}}, pw_w} + {{(COORD_W+1-SR_W){1'b0}}, sr_w};
    wire [COORD_W:0] roi_end_y = {1'b0, roi_y_w} + {{(COORD_W+1-PW_W){1'b0}}, ph_w} + {{(COORD_W+1-SR_W){1'b0}}, sr_w};

    wire flow_bad  = (HAS_FLOW != 0) && flow_en_w && (
                     (prev_addr_q[1:0] != 2'b00) ||
                     (pw_w < 6'd4) || (pw_w > MAX_PW[PW_W-1:0]) ||
                     (ph_w < 6'd4) || (ph_w > MAX_PH[PW_W-1:0]) ||
                     (sr_w < 4'd1) || (sr_w > MAX_SR[SR_W-1:0]) ||
                     (roi_x_w < {{(COORD_W-SR_W){1'b0}}, sr_w}) ||
                     (roi_y_w < {{(COORD_W-SR_W){1'b0}}, sr_w}) ||
                     (roi_end_x > {1'b0, w_w}) ||
                     (roi_end_y > {1'b0, h_w}));

    wire mroi_zero_w = (mroi_w_w == {COORD_W{1'b0}}) && (mroi_h_w == {COORD_W{1'b0}});
    wire mroi_part_w = (mroi_w_w == {COORD_W{1'b0}}) ^  (mroi_h_w == {COORD_W{1'b0}});
    wire [COORD_W:0] mroi_end_x = {1'b0, mroi_x_w} + {1'b0, mroi_w_w};
    wire [COORD_W:0] mroi_end_y = {1'b0, mroi_y_w} + {1'b0, mroi_h_w};

    wire marker_bad = (HAS_MARKER != 0) && marker_en_w && (
                      ((HAS_MARKER_ROI != 0) && (
                          mroi_part_w ||
                          (!mroi_zero_w && ((mroi_end_x > {1'b0, w_w}) || (mroi_end_y > {1'b0, h_w}))) ||
                          (band_w && (thr_w > thr2_w))
                      )));

    wire cfg_bad = mode_bad || frame_bad || flow_bad || marker_bad;

    // ---------------- AXI4 read-burst master ----------------
    wire              flow_rd_start, marker_rd_start;
    wire [ADDR_W-1:0] flow_rd_addr,  marker_rd_addr;
    wire [21:0]       flow_rd_words, marker_rd_words;
    wire              flow_rd_ready, marker_rd_ready;

    wire              axi_rd_start = (state_q == S_FLOW) ? flow_rd_start : marker_rd_start;
    wire [ADDR_W-1:0] axi_rd_addr  = (state_q == S_FLOW) ? flow_rd_addr  : marker_rd_addr;
    wire [21:0]       axi_rd_words = (state_q == S_FLOW) ? flow_rd_words : marker_rd_words;
    wire              axi_rd_ready = (state_q == S_FLOW) ? flow_rd_ready : marker_rd_ready;
    wire              axi_rd_valid, axi_rd_last, axi_rd_busy, axi_err;
    wire [31:0]       axi_rd_data;
    reg               axi_clr_q;

    nexa_vision_axi_m #(.ID_W(ID_W), .ADDR_W(ADDR_W), .MAX_BEATS(MAX_BEATS)) u_axi_m (
        .clk(clk), .rst_n(rst_n),
        .m_awid(m_awid), .m_awaddr(m_awaddr), .m_awlen(m_awlen),
        .m_awsize(m_awsize), .m_awburst(m_awburst),
        .m_awvalid(m_awvalid), .m_awready(m_awready),
        .m_wdata(m_wdata), .m_wstrb(m_wstrb), .m_wlast(m_wlast),
        .m_wvalid(m_wvalid), .m_wready(m_wready),
        .m_bid(m_bid), .m_bresp(m_bresp),
        .m_bvalid(m_bvalid), .m_bready(m_bready),
        .m_arid(m_arid), .m_araddr(m_araddr), .m_arlen(m_arlen),
        .m_arsize(m_arsize), .m_arburst(m_arburst),
        .m_arvalid(m_arvalid), .m_arready(m_arready),
        .m_rid(m_rid), .m_rdata(m_rdata), .m_rresp(m_rresp),
        .m_rlast(m_rlast), .m_rvalid(m_rvalid), .m_rready(m_rready),

        .rd_start_i(axi_rd_start), .rd_addr_i(axi_rd_addr), .rd_words_i(axi_rd_words),
        .rd_valid_o(axi_rd_valid), .rd_data_o(axi_rd_data), .rd_last_o(axi_rd_last),
        .rd_ready_i(axi_rd_ready), .rd_busy_o(axi_rd_busy),
        .clr_err_i(axi_clr_q), .err_o(axi_err)
    );

    // ---------------- Shared sequential multiplier & divider ----------------
    wire                   flow_mul_start, marker_mul_start;
    wire [COORD_W-1:0]     flow_mul_a, flow_mul_b, marker_mul_a, marker_mul_b;
    wire                   mul_busy, mul_done;
    wire [2*COORD_W-1:0]   mul_p;

    wire                   flow_div_start, marker_div_start;
    wire [DIV_N_W-1:0]     flow_div_num,   marker_div_num, div_quo;
    wire [DIV_D_W-1:0]     flow_div_den,   marker_div_den;
    wire                   div_busy, div_done;

    wire               sh_mul_start = (state_q == S_FLOW) ? flow_mul_start : marker_mul_start;
    wire [COORD_W-1:0] sh_mul_a     = (state_q == S_FLOW) ? flow_mul_a     : marker_mul_a;
    wire [COORD_W-1:0] sh_mul_b     = (state_q == S_FLOW) ? flow_mul_b     : marker_mul_b;

    nexa_seq_mul #(.A_W(COORD_W), .B_W(COORD_W)) u_mul (
        .clk(clk), .rst_n(rst_n),
        .start_i(sh_mul_start), .a_i(sh_mul_a), .b_i(sh_mul_b),
        .busy_o(mul_busy), .done_o(mul_done), .p_o(mul_p)
    );

    wire               sh_div_start = (state_q == S_FLOW) ? flow_div_start : marker_div_start;
    wire [DIV_N_W-1:0] sh_div_num   = (state_q == S_FLOW) ? flow_div_num   : marker_div_num;
    wire [DIV_D_W-1:0] sh_div_den   = (state_q == S_FLOW) ? flow_div_den   : marker_div_den;

    nexa_seq_div #(.N_W(DIV_N_W), .D_W(DIV_D_W)) u_div (
        .clk(clk), .rst_n(rst_n),
        .start_i(sh_div_start), .num_i(sh_div_num), .den_i(sh_div_den),
        .busy_o(div_busy), .done_o(div_done), .quo_o(div_quo)
    );

    // ---------------- Optical Flow engine (optional) ----------------
    reg              flow_start_q;
    wire             flow_busy, flow_done, flow_err;
    wire [7:0]       flow_dx, flow_dy;
    wire [15:0]      flow_dx_sub, flow_dy_sub;
    wire             flow_subx_ok, flow_suby_ok;
    wire [SAD_W-1:0] flow_min_sad;

    generate
        if (HAS_FLOW != 0) begin : g_flow
            nexa_vision_flow #(
                .ADDR_W(ADDR_W), .COORD_W(COORD_W),
                .PATCH_AW(PATCH_AW), .SEARCH_AW(SEARCH_AW),
                .PW_W(PW_W), .SR_W(SR_W), .SAD_W(SAD_W),
                .DIV_N_W(DIV_N_W), .DIV_D_W(DIV_D_W),
                .HAS_SUBPIX(HAS_SUBPIX)
            ) u_flow (
                .clk(clk), .rst_n(rst_n),
                .start_i(flow_start_q),
                .prev_addr_i(prev_addr_q), .cur_addr_i(cur_addr_q),
                .w_i(w_w), .roi_x_i(roi_x_w), .roi_y_i(roi_y_w),
                .pw_i(pw_w), .ph_i(ph_w), .sr_i(sr_w),
                .rd_start_o(flow_rd_start), .rd_addr_o(flow_rd_addr), .rd_words_o(flow_rd_words),
                .rd_valid_i(axi_rd_valid && (state_q == S_FLOW)),
                .rd_data_i(axi_rd_data), .rd_ready_o(flow_rd_ready),
                .rd_busy_i(axi_rd_busy), .axi_err_i(axi_err),
                .mul_start_o(flow_mul_start), .mul_a_o(flow_mul_a), .mul_b_o(flow_mul_b),
                .mul_done_i(mul_done && (state_q == S_FLOW)), .mul_p_i(mul_p),
                .div_start_o(flow_div_start), .div_num_o(flow_div_num), .div_den_o(flow_div_den),
                .div_done_i(div_done && (state_q == S_FLOW)), .div_quo_i(div_quo),
                .busy_o(flow_busy), .done_o(flow_done), .err_o(flow_err),
                .dx_o(flow_dx), .dy_o(flow_dy),
                .dx_sub_o(flow_dx_sub), .dy_sub_o(flow_dy_sub),
                .subpix_x_ok_o(flow_subx_ok), .subpix_y_ok_o(flow_suby_ok),
                .min_sad_o(flow_min_sad)
            );
        end else begin : g_no_flow
            assign flow_rd_start  = 1'b0;
            assign flow_rd_addr   = {ADDR_W{1'b0}};
            assign flow_rd_words  = 22'd0;
            assign flow_rd_ready  = 1'b0;
            assign flow_mul_start = 1'b0;
            assign flow_mul_a     = {COORD_W{1'b0}};
            assign flow_mul_b     = {COORD_W{1'b0}};
            assign flow_div_start = 1'b0;
            assign flow_div_num   = {DIV_N_W{1'b0}};
            assign flow_div_den   = {DIV_D_W{1'b0}};
            assign flow_busy      = 1'b0;
            assign flow_done      = 1'b0;
            assign flow_err       = 1'b0;
            assign flow_dx        = 8'd0;
            assign flow_dy        = 8'd0;
            assign flow_dx_sub    = 16'd0;
            assign flow_dy_sub    = 16'd0;
            assign flow_subx_ok   = 1'b0;
            assign flow_suby_ok   = 1'b0;
            assign flow_min_sad   = {SAD_W{1'b0}};
        end
    endgenerate

    // ---------------- Marker Detector engine (optional) ----------------
    reg                marker_start_q;
    wire               marker_busy, marker_done, marker_err, marker_found_raw;
    wire [COORD_W-1:0] marker_cx, marker_cy, marker_xmin, marker_xmax, marker_ymin, marker_ymax;
    wire [AREA_W-1:0]  marker_area;
    wire [7:0]         marker_min_pix, marker_max_pix;

    generate
        if (HAS_MARKER != 0) begin : g_marker
            nexa_vision_marker #(
                .ADDR_W(ADDR_W), .COORD_W(COORD_W), .AREA_W(AREA_W),
                .DIV_N_W(DIV_N_W), .DIV_D_W(DIV_D_W),
                .HAS_MARKER_ROI(HAS_MARKER_ROI)
            ) u_marker (
                .clk(clk), .rst_n(rst_n),
                .start_i(marker_start_q),
                .cur_addr_i(cur_addr_q),
                .w_i(w_w), .h_i(h_w),
                .thresh_i(thr_w), .thresh2_i(thr2_w),
                .polarity_i(pol_w), .band_en_i(band_w),
                .min_area_i(min_a_w),
                .roi_x_i(mroi_x_w), .roi_y_i(mroi_y_w),
                .roi_w_i(mroi_w_w), .roi_h_i(mroi_h_w),
                .rd_start_o(marker_rd_start), .rd_addr_o(marker_rd_addr), .rd_words_o(marker_rd_words),
                .rd_valid_i(axi_rd_valid && (state_q == S_MARKER)),
                .rd_data_i(axi_rd_data), .rd_ready_o(marker_rd_ready),
                .rd_busy_i(axi_rd_busy), .axi_err_i(axi_err),
                .mul_start_o(marker_mul_start), .mul_a_o(marker_mul_a), .mul_b_o(marker_mul_b),
                .mul_done_i(mul_done && (state_q == S_MARKER)), .mul_p_i(mul_p),
                .div_start_o(marker_div_start), .div_num_o(marker_div_num), .div_den_o(marker_div_den),
                .div_done_i(div_done && (state_q == S_MARKER)), .div_quo_i(div_quo),
                .busy_o(marker_busy), .done_o(marker_done), .err_o(marker_err),
                .found_o(marker_found_raw),
                .cx_o(marker_cx), .cy_o(marker_cy),
                .area_o(marker_area),
                .xmin_o(marker_xmin), .xmax_o(marker_xmax),
                .ymin_o(marker_ymin), .ymax_o(marker_ymax),
                .min_pix_o(marker_min_pix), .max_pix_o(marker_max_pix)
            );
        end else begin : g_no_marker
            assign marker_rd_start  = 1'b0;
            assign marker_rd_addr   = {ADDR_W{1'b0}};
            assign marker_rd_words  = 22'd0;
            assign marker_rd_ready  = 1'b0;
            assign marker_mul_start = 1'b0;
            assign marker_mul_a     = {COORD_W{1'b0}};
            assign marker_mul_b     = {COORD_W{1'b0}};
            assign marker_div_start = 1'b0;
            assign marker_div_num   = {DIV_N_W{1'b0}};
            assign marker_div_den   = {DIV_D_W{1'b0}};
            assign marker_busy      = 1'b0;
            assign marker_done      = 1'b0;
            assign marker_err       = 1'b0;
            assign marker_found_raw = 1'b0;
            assign marker_cx        = {COORD_W{1'b0}};
            assign marker_cy        = {COORD_W{1'b0}};
            assign marker_area      = {AREA_W{1'b0}};
            assign marker_xmin      = {COORD_W{1'b0}};
            assign marker_xmax      = {COORD_W{1'b0}};
            assign marker_ymin      = {COORD_W{1'b0}};
            assign marker_ymax      = {COORD_W{1'b0}};
            assign marker_min_pix   = 8'd0;
            assign marker_max_pix   = 8'd0;
        end
    endgenerate

    wire _unused_ok = &{1'b0, reg_rd, reg_addr[1:0], axi_rd_last, mul_busy, div_busy,
                        flow_busy, marker_busy, flow_start_q, marker_start_q,
                        pol_w, min_a_w, band_w, thr_w, thr2_w,
                        mroi_x_w, mroi_y_w, mroi_w_w, mroi_h_w,
                        roi_x_w, roi_y_w, pw_w, ph_w, sr_w};

    wire        busy_w         = (state_q != S_IDLE);
    wire        marker_found_w = marker_done_q & marker_found_raw;
    wire [15:0] dx_s16         = {{8{flow_dx[7]}}, flow_dx};
    wire [15:0] dy_s16         = {{8{flow_dy[7]}}, flow_dy};
    wire        start_req      = reg_wr && (widx == A_CTRL) && reg_wstrb[0] && reg_wdata[0];

    // Zero-padded coordinate pack helpers
    wire [15:0] cx_p16   = {{(16-COORD_W){1'b0}}, marker_cx};
    wire [15:0] cy_p16   = {{(16-COORD_W){1'b0}}, marker_cy};
    wire [15:0] xmin_p16 = {{(16-COORD_W){1'b0}}, marker_xmin};
    wire [15:0] xmax_p16 = {{(16-COORD_W){1'b0}}, marker_xmax};
    wire [15:0] ymin_p16 = {{(16-COORD_W){1'b0}}, marker_ymin};
    wire [15:0] ymax_p16 = {{(16-COORD_W){1'b0}}, marker_ymax};

    // ---------------- Top sequencer & register writes ----------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_q         <= S_IDLE;
            irq_en_q        <= 1'b0;
            mode_q          <= MODE_FLOW;
            done_q          <= 1'b0;
            err_q           <= 1'b0;
            flow_valid_q    <= 1'b0;
            marker_done_q   <= 1'b0;
            prev_addr_q     <= {ADDR_W{1'b0}};
            cur_addr_q      <= {ADDR_W{1'b0}};
            frame_dim_q     <= 32'd0;
            flow_roi_q      <= 32'd0;
            flow_cfg_q      <= 32'd0;
            marker_cfg_q    <= 32'd0;
            marker_roi_xy_q <= 32'd0;
            marker_roi_wh_q <= 32'd0;
            marker_cfg2_q   <= 32'd0;
            cycles_q        <= 32'd0;
            axi_clr_q       <= 1'b0;
            flow_start_q    <= 1'b0;
            marker_start_q  <= 1'b0;
        end else begin
            axi_clr_q      <= 1'b0;
            flow_start_q   <= 1'b0;
            marker_start_q <= 1'b0;

            if (busy_w) cycles_q <= cycles_q + 32'd1;

            if (reg_wr) begin
                case (widx)
                    A_CTRL: begin
                        if (reg_wstrb[0]) begin
                            irq_en_q <= reg_wdata[1];
                            if (!busy_w) mode_q <= reg_wdata[3:2];
                        end
                    end
                    A_STATUS: begin
                        if (reg_wstrb[0]) begin
                            if (reg_wdata[1]) done_q <= 1'b0;
                            if (reg_wdata[2]) err_q  <= 1'b0;
                        end
                    end
                    A_PREV_ADDR:     if (!busy_w) prev_addr_q     <= merge_wstrb(prev_addr_q,     reg_wdata, reg_wstrb);
                    A_CUR_ADDR:      if (!busy_w) cur_addr_q      <= merge_wstrb(cur_addr_q,      reg_wdata, reg_wstrb);
                    A_FRAME_DIM:     if (!busy_w) frame_dim_q     <= merge_wstrb(frame_dim_q,     reg_wdata, reg_wstrb);
                    A_FLOW_ROI:      if (!busy_w) flow_roi_q      <= merge_wstrb(flow_roi_q,      reg_wdata, reg_wstrb);
                    A_FLOW_CFG:      if (!busy_w) flow_cfg_q      <= merge_wstrb(flow_cfg_q,      reg_wdata, reg_wstrb);
                    A_MARKER_CFG:    if (!busy_w) marker_cfg_q    <= merge_wstrb(marker_cfg_q,    reg_wdata, reg_wstrb);
                    A_MARKER_ROI_XY: if (!busy_w) marker_roi_xy_q <= merge_wstrb(marker_roi_xy_q, reg_wdata, reg_wstrb);
                    A_MARKER_ROI_WH: if (!busy_w) marker_roi_wh_q <= merge_wstrb(marker_roi_wh_q, reg_wdata, reg_wstrb);
                    A_MARKER_CFG2:   if (!busy_w) marker_cfg2_q   <= merge_wstrb(marker_cfg2_q,   reg_wdata, reg_wstrb);
                    default: ;
                endcase
            end

            case (state_q)
                S_IDLE: begin
                    if (start_req) begin
                        cycles_q      <= 32'd0;
                        axi_clr_q     <= 1'b1;
                        flow_valid_q  <= 1'b0;
                        marker_done_q <= 1'b0;
                        if (cfg_bad) begin
                            done_q <= 1'b1;
                            err_q  <= 1'b1;
                        end else if (ctrl_mode_eff == MODE_MARKER) begin
                            done_q         <= 1'b0;
                            err_q          <= 1'b0;
                            marker_start_q <= 1'b1;
                            state_q        <= S_MARKER;
                        end else begin
                            done_q       <= 1'b0;
                            err_q        <= 1'b0;
                            flow_start_q <= 1'b1;
                            state_q      <= S_FLOW;
                        end
                    end
                end

                S_FLOW: begin
                    if (flow_done) begin
                        if (flow_err) begin
                            err_q   <= 1'b1;
                            done_q  <= 1'b1;
                            state_q <= S_IDLE;
                        end else begin
                            flow_valid_q <= 1'b1;
                            if (mode_q == MODE_BOTH) begin
                                marker_start_q <= 1'b1;
                                state_q        <= S_MARKER;
                            end else begin
                                done_q  <= 1'b1;
                                state_q <= S_IDLE;
                            end
                        end
                    end
                end

                S_MARKER: begin
                    if (marker_done) begin
                        if (marker_err) begin
                            err_q   <= 1'b1;
                            done_q  <= 1'b1;
                            state_q <= S_IDLE;
                        end else begin
                            marker_done_q <= 1'b1;
                            done_q        <= 1'b1;
                            state_q       <= S_IDLE;
                        end
                    end
                end

                default: state_q <= S_IDLE;
            endcase
        end
    end

    // ---------------- combinational register read mux ----------------
    wire [3:0] cap_bits = {(HAS_MARKER_ROI != 0), (HAS_SUBPIX != 0),
                           (HAS_MARKER != 0),     (HAS_FLOW != 0)};

    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;
        case (widx)
            A_CTRL:          reg_rdata = {28'd0, mode_q, irq_en_q, 1'b0};
            A_STATUS:        reg_rdata = {25'd0, flow_suby_ok, flow_subx_ok, marker_found_w, flow_valid_q, err_q, done_q, busy_w};
            A_PREV_ADDR:     reg_rdata = prev_addr_q;
            A_CUR_ADDR:      reg_rdata = cur_addr_q;
            A_FRAME_DIM:     reg_rdata = frame_dim_q;
            A_FLOW_ROI:      reg_rdata = flow_roi_q;
            A_FLOW_CFG:      reg_rdata = flow_cfg_q;
            A_MARKER_CFG:    reg_rdata = marker_cfg_q;
            A_FLOW_RES:      begin reg_rdata = {dy_s16, dx_s16};                    if (reg_pwrite) reg_err = 1'b1; end
            A_FLOW_SAD:      begin reg_rdata = {{(32-SAD_W){1'b0}}, flow_min_sad};  if (reg_pwrite) reg_err = 1'b1; end
            A_MARKER_CENT:   begin reg_rdata = {cy_p16, cx_p16};                    if (reg_pwrite) reg_err = 1'b1; end
            A_MARKER_AREA:   begin reg_rdata = {{(32-AREA_W){1'b0}}, marker_area};  if (reg_pwrite) reg_err = 1'b1; end
            A_MARKER_BBOX_X: begin reg_rdata = {xmax_p16, xmin_p16};                if (reg_pwrite) reg_err = 1'b1; end
            A_MARKER_BBOX_Y: begin reg_rdata = {ymax_p16, ymin_p16};                if (reg_pwrite) reg_err = 1'b1; end
            A_INFO:          begin reg_rdata = {4'h2, cap_bits, MAX_SR[7:0], MAX_PH[7:0], MAX_PW[7:0]}; if (reg_pwrite) reg_err = 1'b1; end
            A_CYCLES:        begin reg_rdata = cycles_q;                            if (reg_pwrite) reg_err = 1'b1; end
            A_FLOW_SUB:      begin reg_rdata = {flow_dy_sub, flow_dx_sub};          if (reg_pwrite) reg_err = 1'b1; end
            A_MARKER_ROI_XY: reg_rdata = marker_roi_xy_q;
            A_MARKER_ROI_WH: reg_rdata = marker_roi_wh_q;
            A_MARKER_CFG2:   reg_rdata = marker_cfg2_q;
            A_MARKER_STAT:   begin reg_rdata = {16'd0, marker_max_pix, marker_min_pix}; if (reg_pwrite) reg_err = 1'b1; end
            default:         reg_err = 1'b1;
        endcase
    end

    assign irq_o = irq_en_q & (done_q | err_q);

endmodule
