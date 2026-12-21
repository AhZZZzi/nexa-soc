//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_npu_ctrl.v
//  Module      : nexa_npu_ctrl
//  Description : Controller of the NPU. AXI4 register slave + the sequencer of
//                one convolution layer: 3x3 or 1x1 kernel, stride 1, no
//                padding, INT8, any number of input channels, LANES output
//                channels at a time, optional fused 2x2 max-pool.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.1
//  Registers   : (word offsets from the NPU window base)
//                0x00 CTRL       [0] START (write 1)   [1] IRQ_EN
//                0x04 STATUS     [0] BUSY (RO)  [1] DONE (W1C)  [2] ERR (W1C)
//                0x08 IN_ADDR    input  feature map, NHWC  bytes (word aligned)
//                0x0C WGT_ADDR   weights, layout [group][tap][lane] (word aligned)
//                0x10 BIAS_ADDR  biases, INT32 [cout] (word aligned)
//                0x14 OUT_ADDR   output feature map, NHWC (LANES-byte aligned)
//                0x18 DIM        [7:0] W  [15:8] H  [23:16] CIN  [31:24] COUT
//                0x1C QUANT      [4:0] SHIFT   [8] RELU   [9] POOL (2x2 max-pool,
//                                stride 2, after ReLU)   [10] K1 (1x1 kernel)
//                0x20 INFO       [7:0] LANES [15:8] MAX_GROUPS [23:16]
//                                FIFO_DEPTH [31:24] version (RO)
//                0x24 CYCLES     clock cycles of the last run (RO)
//                Config registers are locked while BUSY. A bad configuration
//                sets DONE + ERR without running. irq_o = IRQ_EN & (DONE | ERR).
//  Layout      : input  address of pixel (y,x), channel c : (y*W + x)*CIN + c
//                output address of pixel (y,x), channel c : (y*OW + x)*COUT + c
//                with OW = W-2, OH = H-2, so a layer output is the NHWC input of
//                the next layer.
//                tap index t = (ky*3 + kx)*CIN + ci. Weight memory: for group g
//                (LANES output channels), tap t, lane l: byte at
//                ((g*TAPS + t)*LANES + l), TAPS = 9*CIN.
//  Sequence    : START -> geometry products (nexa_seq_mul) -> checks ->
//                load weights, biases, input -> per group: bias read, issue all
//                taps of all pixels (credit based) -> drain -> next group.
//  Notes       : - The tap address generators only use adders (no multiplier in
//                  the inner loop). Taps of one kernel row are contiguous in
//                  NHWC memory, so the inner address just increments.
//                - A pixel is started only when a result slot is free, so the
//                  result FIFO can never overflow and the MAC pipeline never
//                  has to stall once a pixel has started.
//                - Group results are stored by the AXI write engine while the
//                  next pixel is being computed.
//                - A CTRL write also sets IRQ_EN from bit 1, so keep bit 1 set
//                  when writing START if the interrupt is wanted.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_npu_ctrl #(
    parameter ID_W        = 4,
    parameter LANES       = 8,
    parameter LANES_LOG2  = 3,
    parameter IBUF_AW     = 14,
    parameter WBUF_AW     = 11,
    parameter BBUF_AW     = 3,
    parameter FIFO_DEPTH  = 8,
    parameter LB_AW       = 7,
    parameter RD_W        = 19
) (
    input  wire                 clk,
    input  wire                 rst_n,

    // ---------------- AXI4 register slave ----------------
    input  wire [ID_W-1:0]      s_awid,
    input  wire [31:0]          s_awaddr,
    input  wire                 s_awvalid,
    output wire                 s_awready,
    input  wire [31:0]          s_wdata,
    input  wire [3:0]           s_wstrb,
    input  wire                 s_wvalid,
    output wire                 s_wready,
    output wire [ID_W-1:0]      s_bid,
    output wire [1:0]           s_bresp,
    output wire                 s_bvalid,
    input  wire                 s_bready,
    input  wire [ID_W-1:0]      s_arid,
    input  wire [31:0]          s_araddr,
    input  wire                 s_arvalid,
    output wire                 s_arready,
    output wire [ID_W-1:0]      s_rid,
    output wire [31:0]          s_rdata,
    output wire [1:0]           s_rresp,
    output wire                 s_rlast,
    output wire                 s_rvalid,
    input  wire                 s_rready,

    // ---------------- AXI master engines ----------------
    output wire                 rd_start_o,
    output wire [31:0]          rd_addr_o,
    output wire [RD_W-1:0]      rd_words_o,
    input  wire                 rd_valid_i,
    input  wire [31:0]          rd_data_i,
    input  wire                 rd_done_i,
    output wire                 st_start_o,
    output wire [31:0]          st_addr_o,
    output wire [15:0]          st_stride_o,
    input  wire                 st_busy_i,
    input  wire                 axi_err_i,
    output wire                 axi_clr_o,
    input  wire                 res_pop_i,
    input  wire                 res_drop_i,

    // ---------------- core: load side ----------------
    output wire [31:0]          ld_wdata_o,
    output wire                 ibuf_we_o,
    output wire [IBUF_AW-3:0]   ibuf_waddr_o,
    output wire [LANES/4-1:0]   wbuf_we_o,
    output wire [WBUF_AW-1:0]   wbuf_waddr_o,
    output wire [LANES-1:0]     bbuf_we_o,
    output wire [BBUF_AW-1:0]   bbuf_waddr_o,

    // ---------------- core: issue side ----------------
    output wire                 iss_valid_o,
    output wire                 iss_first_o,
    output wire                 iss_last_o,
    output wire [IBUF_AW-1:0]   iss_iaddr_o,
    output wire [WBUF_AW-1:0]   iss_waddr_o,
    output wire                 bias_rd_o,
    output wire [BBUF_AW-1:0]   bias_raddr_o,
    output wire [4:0]           shift_o,
    output wire                 relu_o,
    output wire                 pool_en_o,
    output wire [7:0]           pool_ow_o,
    output wire                 pool_clr_o,

    output wire                 irq_o
);

    localparam NB           = LANES / 4;
    localparam [7:0] INFO_LANES = LANES[7:0];
    localparam [7:0] INFO_FIFO  = FIFO_DEPTH[7:0];
    localparam [7:0] INFO_OG    = 1 << BBUF_AW;
    localparam MAX_OG       = 1 << BBUF_AW;
    localparam IBUF_BYTES   = 1 << IBUF_AW;
    localparam WBUF_ENTRIES = 1 << WBUF_AW;
    localparam IADDR_W      = (IBUF_AW > 16) ? IBUF_AW : 16;
    localparam WADDR_W      = (WBUF_AW > 16) ? WBUF_AW : 16;
    localparam LDROW_W      = (IADDR_W > WADDR_W) ? IADDR_W : WADDR_W;
    localparam OG_W         = (BBUF_AW >= 6) ? (BBUF_AW + 1) : 6;

    localparam [11:0] A_CTRL = 12'd0, A_STATUS = 12'd1, A_IN   = 12'd2,
                      A_WGT  = 12'd3, A_BIAS   = 12'd4, A_OUT  = 12'd5,
                      A_DIM  = 12'd6, A_QUANT  = 12'd7, A_INFO = 12'd8,
                      A_CYC  = 12'd9;

    localparam [4:0] S_IDLE = 5'd0,  S_MUL_START = 5'd1, S_MUL_WAIT = 5'd2,
                     S_CHECK = 5'd3, S_LD_START = 5'd4,  S_LD_WAIT = 5'd5,
                     S_LD_FLUSH = 5'd6, S_GRP = 5'd7,    S_RUN = 5'd8,
                     S_DRAIN = 5'd9, S_NEXTG = 5'd10,    S_FIN = 5'd11;

    localparam [1:0] K_W = 2'd0, K_B = 2'd1, K_I = 2'd2;

    //==========================================================================
    // register interface
    //==========================================================================
    wire        reg_wr, reg_rd, reg_pwrite;
    wire [15:0] reg_addr;
    wire [31:0] reg_wdata;
    wire [3:0]  reg_wstrb;
    reg  [31:0] reg_rdata;
    reg         reg_err;

    nexa_axi_regif #(.ID_W(ID_W), .REG_AW(16)) u_cfg (
        .clk(clk), .rst_n(rst_n),
        .s_awid(s_awid), .s_awaddr(s_awaddr), .s_awvalid(s_awvalid), .s_awready(s_awready),
        .s_wdata(s_wdata), .s_wstrb(s_wstrb), .s_wvalid(s_wvalid), .s_wready(s_wready),
        .s_bid(s_bid), .s_bresp(s_bresp), .s_bvalid(s_bvalid), .s_bready(s_bready),
        .s_arid(s_arid), .s_araddr(s_araddr), .s_arvalid(s_arvalid), .s_arready(s_arready),
        .s_rid(s_rid), .s_rdata(s_rdata), .s_rresp(s_rresp), .s_rlast(s_rlast),
        .s_rvalid(s_rvalid), .s_rready(s_rready),
        .reg_wr(reg_wr), .reg_rd(reg_rd), .reg_pwrite(reg_pwrite),
        .reg_addr(reg_addr), .reg_wdata(reg_wdata), .reg_wstrb(reg_wstrb),
        .reg_rdata(reg_rdata), .reg_err(reg_err)
    );

    wire [11:0] widx = reg_addr[13:2];

    function [31:0] merge;
        input [31:0] old;
        input [31:0] nw;
        input [3:0]  st;
        begin
            merge = { st[3] ? nw[31:24] : old[31:24],
                      st[2] ? nw[23:16] : old[23:16],
                      st[1] ? nw[15:8]  : old[15:8],
                      st[0] ? nw[7:0]   : old[7:0] };
        end
    endfunction

    //==========================================================================
    // state
    //==========================================================================
    reg [4:0]  state_q;
    reg        irq_en_q, busy_q, done_q, err_q;
    reg [31:0] in_addr_q, wgt_addr_q, bias_addr_q, out_addr_q, dim_q, quant_q;

    wire [7:0] w_q    = dim_q[7:0];
    wire [7:0] h_q    = dim_q[15:8];
    wire [7:0] cin_q  = dim_q[23:16];
    wire [7:0] cout_q = dim_q[31:24];

    // derived layer geometry (non-reset datapath)
    reg [7:0]          ow_m1_q, oh_m1_q;
    reg [11:0]         taps_q, tmax_q;
    reg [10:0]         jmax_q;
    reg [OG_W-1:0]     og_n_q;
    reg [15:0]         rowstride_q;
    reg [23:0]         in_bytes_q;
    reg [16:0]         wentries_q;
    reg [RD_W-1:0]     in_words_q, w_words_q;

    // ---- configuration check (combinational on the registers) ----
    wire pool_q   = quant_q[9];
    wire k1_q     = quant_q[10];
    wire [8:0] kmin  = k1_q ? 9'd1 : 9'd3;
    wire [8:0] ow_c  = {1'b0, w_q} + 9'd1 - kmin;           // conv output width
    wire [8:0] oh_c  = {1'b0, h_q} + 9'd1 - kmin;
    wire pool_bad = pool_q & ((ow_c < 9'd2) | (oh_c < 9'd2) | ((ow_c >> 1) > (1 << LB_AW)));
    wire dim_bad  = ({1'b0, w_q} < kmin) | ({1'b0, h_q} < kmin) | pool_bad |
                    (cin_q == 8'd0) | (cout_q == 8'd0) |
                    (cout_q[LANES_LOG2-1:0] != {LANES_LOG2{1'b0}}) |
                    ({2'd0, cout_q[7:LANES_LOG2]} > MAX_OG);
    wire addr_bad = (in_addr_q[1:0] != 2'b00) | (wgt_addr_q[1:0] != 2'b00) |
                    (bias_addr_q[1:0] != 2'b00) |
                    (out_addr_q[LANES_LOG2-1:0] != {LANES_LOG2{1'b0}});
    wire cfg_bad  = dim_bad | addr_bad;

    wire start_req = reg_wr && (widx == A_CTRL) && reg_wstrb[0] && reg_wdata[0];
    wire start_ok  = (state_q == S_IDLE) && !busy_q && start_req;

    //==========================================================================
    // geometry products (shared sequential multiplier)
    //==========================================================================
    reg  [1:0]  mstep_q;
    wire        mul_busy, mul_done;
    wire [31:0] mul_p;
    reg  [15:0] mul_a;
    reg  [15:0] mul_b;

    always @* begin
        case (mstep_q)
            2'd0:    begin mul_a = {8'd0, w_q};              mul_b = {8'd0, cin_q}; end
            2'd1:    begin mul_a = {8'd0, h_q};              mul_b = rowstride_q;   end
            default: begin mul_a = {{(16-OG_W){1'b0}}, og_n_q}; mul_b = {4'd0, taps_q}; end
        endcase
    end

    nexa_seq_mul #(.A_W(16), .B_W(16)) u_mul (
        .clk(clk), .rst_n(rst_n),
        .start_i(state_q == S_MUL_START), .a_i(mul_a), .b_i(mul_b),
        .busy_o(mul_busy), .done_o(mul_done), .p_o(mul_p)
    );

    //==========================================================================
    // loader
    //==========================================================================
    reg [1:0]          ld_kind_q;
    reg [5:0]          ld_bank_q, ld_bank_max_q;
    reg [LDROW_W-1:0]  ld_row_q;
    reg                ld_v_q;
    reg [31:0]         ld_d_q;

    assign rd_start_o = (state_q == S_LD_START);
    assign rd_addr_o  = (ld_kind_q == K_W) ? wgt_addr_q :
                        (ld_kind_q == K_B) ? bias_addr_q : in_addr_q;
    assign rd_words_o = (ld_kind_q == K_W) ? w_words_q :
                        (ld_kind_q == K_B) ? {{(RD_W-8){1'b0}}, cout_q} : in_words_q;

    assign ld_wdata_o   = ld_d_q;
    assign ibuf_we_o    = ld_v_q & (ld_kind_q == K_I);
    assign ibuf_waddr_o = ld_row_q[IBUF_AW-3:0];
    assign wbuf_waddr_o = ld_row_q[WBUF_AW-1:0];
    assign bbuf_waddr_o = ld_row_q[BBUF_AW-1:0];

    genvar g;
    generate
        for (g = 0; g < NB; g = g + 1) begin : g_wwe
            assign wbuf_we_o[g] = ld_v_q & (ld_kind_q == K_W) & (ld_bank_q == g);
        end
        for (g = 0; g < LANES; g = g + 1) begin : g_bwe
            assign bbuf_we_o[g] = ld_v_q & (ld_kind_q == K_B) & (ld_bank_q == g);
        end
    endgenerate

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) ld_v_q <= 1'b0;
        else        ld_v_q <= rd_valid_i;
    end
    always @(posedge clk) ld_d_q <= rd_data_i;

    //==========================================================================
    // sequencer
    //==========================================================================
    reg [OG_W-1:0]     og_q;
    reg [WADDR_W-1:0]  wgt_base_q, waddr_q;
    reg [7:0]          ox_q, oy_q;
    reg [11:0]         t_q;
    reg [10:0]         j_q;
    reg [IADDR_W-1:0]  pix_base_q, row_start_q, iaddr_q, row_ptr_q;
    reg [4:0]          pend_q;
    reg [31:0]         cyc_q, perf_q;

    wire run       = (state_q == S_RUN);
    wire can_issue = run & ((t_q != 12'd0) | (pend_q < FIFO_DEPTH[4:0]));
    wire t_first   = (t_q == 12'd0);
    wire t_last    = (t_q == tmax_q);
    wire pend_inc  = can_issue & t_first;

    assign iss_valid_o  = can_issue;
    assign iss_first_o  = t_first;
    assign iss_last_o   = t_last;
    assign iss_iaddr_o  = iaddr_q[IBUF_AW-1:0];
    assign iss_waddr_o  = waddr_q[WBUF_AW-1:0];

    assign bias_rd_o    = (state_q == S_GRP);
    assign bias_raddr_o = og_q[BBUF_AW-1:0];
    assign st_start_o   = (state_q == S_GRP);
    assign st_addr_o    = out_addr_q + ({{(32-OG_W-LANES_LOG2){1'b0}}, og_q, {LANES_LOG2{1'b0}}});
    assign st_stride_o  = {8'd0, cout_q};
    assign shift_o      = quant_q[4:0];
    assign relu_o       = quant_q[8];
    assign pool_en_o    = quant_q[9];
    assign pool_ow_o    = ow_m1_q + 8'd1;
    assign pool_clr_o   = (state_q == S_GRP);
    assign axi_clr_o    = start_ok & ~cfg_bad;

    //==========================================================================
    // main FSM (control / config / status async-reset; datapath non-reset)
    //==========================================================================
    wire [23:0] in_bytes_p3_w = in_bytes_q + 24'd3;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_q     <= S_IDLE;
            irq_en_q    <= 1'b0;
            busy_q      <= 1'b0;
            done_q      <= 1'b0;
            err_q       <= 1'b0;
            in_addr_q   <= 32'd0;
            wgt_addr_q  <= 32'd0;
            bias_addr_q <= 32'd0;
            out_addr_q  <= 32'd0;
            dim_q       <= 32'd0;
            quant_q     <= 32'd0;
            mstep_q     <= 2'd0;
            ld_kind_q   <= K_W;
            pend_q      <= 5'd0;
            perf_q      <= 32'd0;
        end else begin
            // ---------------- register writes ----------------
            if (reg_wr) begin
                case (widx)
                    A_CTRL:   if (reg_wstrb[0]) irq_en_q <= reg_wdata[1];
                    A_STATUS: begin
                        if (reg_wstrb[0] && reg_wdata[1]) done_q <= 1'b0;   // W1C
                        if (reg_wstrb[0] && reg_wdata[2]) err_q  <= 1'b0;   // W1C
                    end
                    A_IN:    if (!busy_q) in_addr_q   <= merge(in_addr_q,   reg_wdata, reg_wstrb);
                    A_WGT:   if (!busy_q) wgt_addr_q  <= merge(wgt_addr_q,  reg_wdata, reg_wstrb);
                    A_BIAS:  if (!busy_q) bias_addr_q <= merge(bias_addr_q, reg_wdata, reg_wstrb);
                    A_OUT:   if (!busy_q) out_addr_q  <= merge(out_addr_q,  reg_wdata, reg_wstrb);
                    A_DIM:   if (!busy_q) dim_q       <= merge(dim_q,       reg_wdata, reg_wstrb);
                    A_QUANT: if (!busy_q) quant_q     <= merge(quant_q,     reg_wdata, reg_wstrb);
                    default: ;
                endcase
            end

            // ---------------- result slot accounting ----------------
            // a slot is released when its word is popped from the FIFO, or
            // when the pool absorbed it without producing an output word
            if (state_q == S_GRP) pend_q <= 5'd0;
            else                  pend_q <= pend_q + {4'd0, pend_inc} - {4'd0, res_pop_i} - {4'd0, res_drop_i};

            // ---------------- FSM ----------------
            case (state_q)
                S_IDLE: begin
                    if (start_ok) begin
                        if (cfg_bad) begin
                            done_q <= 1'b1;
                            err_q  <= 1'b1;
                        end else begin
                            busy_q  <= 1'b1;
                            mstep_q <= 2'd0;
                            state_q <= S_MUL_START;
                        end
                    end
                end

                S_MUL_START: state_q <= S_MUL_WAIT;

                S_MUL_WAIT: begin
                    if (mul_done) begin
                        if (mstep_q == 2'd2) state_q <= S_CHECK;
                        else begin
                            mstep_q <= mstep_q + 2'd1;
                            state_q <= S_MUL_START;
                        end
                    end
                end

                S_CHECK: begin
                    if ((in_bytes_q > IBUF_BYTES) || (wentries_q > WBUF_ENTRIES)) begin
                        err_q   <= 1'b1;
                        state_q <= S_FIN;
                    end else begin
                        ld_kind_q <= K_W;
                        state_q   <= S_LD_START;
                    end
                end

                S_LD_START: state_q <= S_LD_WAIT;

                S_LD_WAIT: begin
                    if (rd_done_i) state_q <= S_LD_FLUSH;
                end

                // 1 cycle for registered ld_v_q write of the final word to commit to RAM
                S_LD_FLUSH: begin
                    if (axi_err_i) begin
                        err_q   <= 1'b1;
                        state_q <= S_FIN;
                    end else begin
                        case (ld_kind_q)
                            K_W: begin ld_kind_q <= K_B; state_q <= S_LD_START; end
                            K_B: begin ld_kind_q <= K_I; state_q <= S_LD_START; end
                            default: state_q <= S_GRP;
                        endcase
                    end
                end

                S_GRP: state_q <= S_RUN;

                S_RUN: begin
                    if (can_issue && t_last && (ox_q == ow_m1_q) && (oy_q == oh_m1_q))
                        state_q <= S_DRAIN;
                end

                S_DRAIN: begin
                    if (pend_q == 5'd0 && !st_busy_i) state_q <= S_NEXTG;
                end

                S_NEXTG: begin
                    if ((og_q + {{(OG_W-1){1'b0}}, 1'b1}) >= og_n_q) state_q <= S_FIN;
                    else                                             state_q <= S_GRP;
                end

                S_FIN: begin
                    busy_q  <= 1'b0;
                    done_q  <= 1'b1;
                    if (axi_err_i) err_q <= 1'b1;
                    perf_q  <= cyc_q;
                    state_q <= S_IDLE;
                end

                default: state_q <= S_IDLE;
            endcase
        end
    end

    always @(posedge clk) begin
        if (busy_q) cyc_q <= cyc_q + 32'd1;

        if (ld_v_q) begin
            if (ld_bank_q == ld_bank_max_q) begin
                ld_bank_q <= 6'd0;
                ld_row_q  <= ld_row_q + {{(LDROW_W-1){1'b0}}, 1'b1};
            end else begin
                ld_bank_q <= ld_bank_q + 6'd1;
            end
        end

        case (state_q)
            S_IDLE: begin
                if (start_ok && !cfg_bad) begin
                    cyc_q      <= 32'd0;
                    ow_m1_q    <= w_q - (k1_q ? 8'd1 : 8'd3);
                    oh_m1_q    <= h_q - (k1_q ? 8'd1 : 8'd3);
                    taps_q     <= k1_q ? {4'd0, cin_q}
                                       : ({1'b0, cin_q, 3'b000} + {4'd0, cin_q});
                    tmax_q     <= k1_q ? ({4'd0, cin_q} - 12'd1)
                                       : ({1'b0, cin_q, 3'b000} + {4'd0, cin_q} - 12'd1);
                    jmax_q     <= k1_q ? ({3'd0, cin_q} - 11'd1)
                                       : ({2'd0, cin_q, 1'b0} + {3'd0, cin_q} - 11'd1);
                    og_n_q     <= {{(OG_W-(8-LANES_LOG2)){1'b0}}, cout_q[7:LANES_LOG2]};
                    og_q       <= {OG_W{1'b0}};
                    wgt_base_q <= {WADDR_W{1'b0}};
                end
            end

            S_MUL_WAIT: begin
                if (mul_done) begin
                    case (mstep_q)
                        2'd0:    rowstride_q <= mul_p[15:0];
                        2'd1:    in_bytes_q  <= mul_p[23:0];
                        default: wentries_q  <= mul_p[16:0];
                    endcase
                end
            end

            S_CHECK: begin
                in_words_q <= in_bytes_p3_w[RD_W+1:2];
                w_words_q  <= {{(RD_W-17){1'b0}}, wentries_q} << (LANES_LOG2 - 2);
            end

            S_LD_START: begin
                ld_bank_q <= 6'd0;
                ld_row_q  <= {LDROW_W{1'b0}};
                case (ld_kind_q)
                    K_W:     ld_bank_max_q <= NB[5:0] - 6'd1;
                    K_B:     ld_bank_max_q <= LANES[5:0] - 6'd1;
                    default: ld_bank_max_q <= 6'd0;
                endcase
            end

            S_GRP: begin
                ox_q        <= 8'd0;
                oy_q        <= 8'd0;
                t_q         <= 12'd0;
                j_q         <= 11'd0;
                pix_base_q  <= {IADDR_W{1'b0}};
                row_start_q <= {IADDR_W{1'b0}};
                iaddr_q     <= {IADDR_W{1'b0}};
                row_ptr_q   <= {IADDR_W{1'b0}};
                waddr_q     <= wgt_base_q;
            end

            S_RUN: begin
                if (can_issue) begin
                    if (t_last) begin
                        t_q     <= 12'd0;
                        j_q     <= 11'd0;
                        waddr_q <= wgt_base_q;
                        if (ox_q == ow_m1_q) begin
                            ox_q <= 8'd0;
                            if (oy_q != oh_m1_q) begin
                                oy_q        <= oy_q + 8'd1;
                                row_start_q <= row_start_q + {{(IADDR_W-16){1'b0}}, rowstride_q};
                                pix_base_q  <= row_start_q + {{(IADDR_W-16){1'b0}}, rowstride_q};
                                iaddr_q     <= row_start_q + {{(IADDR_W-16){1'b0}}, rowstride_q};
                                row_ptr_q   <= row_start_q + {{(IADDR_W-16){1'b0}}, rowstride_q};
                            end
                        end else begin
                            ox_q       <= ox_q + 8'd1;
                            pix_base_q <= pix_base_q + {{(IADDR_W-8){1'b0}}, cin_q};
                            iaddr_q    <= pix_base_q + {{(IADDR_W-8){1'b0}}, cin_q};
                            row_ptr_q  <= pix_base_q + {{(IADDR_W-8){1'b0}}, cin_q};
                        end
                    end else begin
                        t_q     <= t_q + 12'd1;
                        waddr_q <= waddr_q + {{(WADDR_W-1){1'b0}}, 1'b1};
                        if (j_q == jmax_q) begin
                            j_q       <= 11'd0;
                            row_ptr_q <= row_ptr_q + {{(IADDR_W-16){1'b0}}, rowstride_q};
                            iaddr_q   <= row_ptr_q + {{(IADDR_W-16){1'b0}}, rowstride_q};
                        end else begin
                            j_q     <= j_q + 11'd1;
                            iaddr_q <= iaddr_q + {{(IADDR_W-1){1'b0}}, 1'b1};
                        end
                    end
                end
            end

            S_NEXTG: begin
                if ((og_q + {{(OG_W-1){1'b0}}, 1'b1}) < og_n_q) begin
                    og_q       <= og_q + {{(OG_W-1){1'b0}}, 1'b1};
                    wgt_base_q <= wgt_base_q + {{(WADDR_W-12){1'b0}}, taps_q};
                end
            end

            default: ;
        endcase
    end

    //==========================================================================
    // register read / error decode
    //==========================================================================
    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;
        case (widx)
            A_CTRL:   reg_rdata = {30'd0, irq_en_q, 1'b0};
            A_STATUS: reg_rdata = {29'd0, err_q, done_q, busy_q};
            A_IN:     reg_rdata = in_addr_q;
            A_WGT:    reg_rdata = wgt_addr_q;
            A_BIAS:   reg_rdata = bias_addr_q;
            A_OUT:    reg_rdata = out_addr_q;
            A_DIM:    reg_rdata = dim_q;
            A_QUANT:  reg_rdata = quant_q;
            A_INFO:   begin
                reg_rdata = {8'd1, INFO_FIFO, INFO_OG, INFO_LANES};
                reg_err   = reg_pwrite;
            end
            A_CYC:    begin reg_rdata = perf_q; reg_err = reg_pwrite; end
            default:  reg_err = 1'b1;
        endcase
    end

    assign irq_o = irq_en_q & (done_q | err_q);

endmodule
