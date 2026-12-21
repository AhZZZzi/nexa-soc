//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_npu_axi_m.v
//  Module      : nexa_npu_axi_m
//  Description : AXI4 master of the NPU with two independent engines:
//                  READ  : streams a block of 32-bit words from memory (INCR
//                          bursts up to MAX_RD_BURST, never crossing 4 KB) to
//                          the controller, used to load input, weights, bias.
//                  WRITE : drains result words (LANES bytes each) from the
//                          result FIFO. Issues AW and W concurrently to avoid
//                          handshake bubbles, and coalesces contiguous output
//                          pixels (st_stride == LANES) into multi-pixel INCR
//                          bursts (up to MAX_WR_BURST beats, within 4 KB).
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.2
//  Notes       : - rd_valid_o / rd_data_o are registered and never stall:
//                  the consumer must accept every word (the controller writes
//                  it straight into a local RAM).
//                - rd_done_o pulses together with the last word.
//                - rd_start_i / st_start_i are ignored while the engine is busy.
//                - Result addresses must be LANES-byte aligned (checked by the
//                  controller), so bursts never cross 4 KB.
//                - err_o is sticky; it is cleared by clr_err_i (pulse at the
//                  start of every run). It is set by any RRESP / BRESP other
//                  than OKAY.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_npu_axi_m #(
    parameter ID_W         = 4,
    parameter LANES        = 8,
    parameter FIFO_AW      = 3,
    parameter RD_W         = 19,
    parameter MAX_RD_BURST = 64,
    parameter MAX_WR_BURST = 32
) (
    input  wire                 clk,
    input  wire                 rst_n,

    // ---------------- AXI4 master ----------------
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

    // ---------------- read engine (block load) ----------------
    input  wire                 rd_start_i,
    input  wire [31:0]          rd_addr_i,
    input  wire [RD_W-1:0]      rd_words_i,
    output reg                  rd_valid_o,
    output reg  [31:0]          rd_data_o,
    output wire                 rd_busy_o,
    output reg                  rd_done_o,

    // ---------------- write engine (results) ----------------
    input  wire                 st_start_i,
    input  wire [31:0]          st_addr_i,
    input  wire [15:0]          st_stride_i,
    input  wire                 res_valid_i,
    output wire                 res_ready_o,
    input  wire [LANES*8-1:0]   res_data_i,
    input  wire [FIFO_AW:0]     res_count_i,
    output wire                 st_busy_o,

    // ---------------- status ----------------
    input  wire                 clr_err_i,
    output reg                  err_o
);

    localparam integer NB         = LANES / 4;
    localparam integer LANES_L2   = $clog2(LANES);
    localparam integer MAX_WR_PIX = (MAX_WR_BURST >= NB) ? (MAX_WR_BURST / NB) : 1;
    localparam [4:0]   NB_M1      = NB[4:0] - 5'd1;

    //==========================================================================
    // READ engine (datapath registers non-reset; control state async-reset)
    //==========================================================================
    localparam [1:0] R_IDLE = 2'd0, R_PLAN = 2'd1, R_AR = 2'd2, R_R = 2'd3;

    reg [1:0]       rstate_q;
    reg [31:0]      raddr_q;
    reg [RD_W-1:0]  rrem_q;
    reg [8:0]       rbeats_q;                          // 1 .. 256
    reg             arvalid_q;

    wire [12:0] rbytes_4k = 13'd4096 - {1'b0, raddr_q[11:0]};
    wire [10:0] rwords_4k = rbytes_4k[12:2];           // 1 .. 1024

    reg [RD_W-1:0] rplan;
    always @* begin
        rplan = rrem_q;
        if (rplan > MAX_RD_BURST[RD_W-1:0])         rplan = MAX_RD_BURST[RD_W-1:0];
        if (rplan > {{(RD_W-11){1'b0}}, rwords_4k}) rplan = {{(RD_W-11){1'b0}}, rwords_4k};
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rstate_q   <= R_IDLE;
            arvalid_q  <= 1'b0;
            rd_valid_o <= 1'b0;
            rd_done_o  <= 1'b0;
        end else begin
            rd_valid_o <= 1'b0;
            rd_done_o  <= 1'b0;
            case (rstate_q)
                R_IDLE: begin
                    if (rd_start_i) begin
                        if (rd_words_i == {RD_W{1'b0}}) rd_done_o <= 1'b1;
                        else                            rstate_q  <= R_PLAN;
                    end
                end
                R_PLAN: begin
                    arvalid_q <= 1'b1;
                    rstate_q  <= R_AR;
                end
                R_AR: begin
                    if (arvalid_q && m_arready) begin
                        arvalid_q <= 1'b0;
                        rstate_q  <= R_R;
                    end
                end
                R_R: begin                              // m_rready = 1 in this state
                    if (m_rvalid) begin
                        rd_valid_o <= 1'b1;
                        if (m_rlast) begin
                            if (rrem_q == {{(RD_W-9){1'b0}}, rbeats_q}) begin
                                rd_done_o <= 1'b1;
                                rstate_q  <= R_IDLE;
                            end else begin
                                rstate_q  <= R_PLAN;
                            end
                        end
                    end
                end
            endcase
        end
    end

    always @(posedge clk) begin
        case (rstate_q)
            R_IDLE: begin
                if (rd_start_i && (rd_words_i != {RD_W{1'b0}})) begin
                    raddr_q <= rd_addr_i;
                    rrem_q  <= rd_words_i;
                end
            end
            R_PLAN: rbeats_q <= rplan[8:0];
            R_R: begin
                if (m_rvalid) begin
                    rd_data_o <= m_rdata;
                    if (m_rlast) begin
                        raddr_q <= raddr_q + {21'd0, rbeats_q, 2'b00};
                        rrem_q  <= rrem_q - {{(RD_W-9){1'b0}}, rbeats_q};
                    end
                end
            end
            default: ;
        endcase
    end

    wire [8:0] arlen_w = rbeats_q - 9'd1;

    assign m_arid    = {ID_W{1'b0}};
    assign m_araddr  = raddr_q;
    assign m_arlen   = arlen_w[7:0];
    assign m_arsize  = 3'b010;
    assign m_arburst = 2'b01;
    assign m_arvalid = arvalid_q;
    assign m_rready  = (rstate_q == R_R);
    assign rd_busy_o = (rstate_q != R_IDLE);

    //==========================================================================
    // WRITE engine (concurrent AW+W + coalesced contiguous pixel bursts)
    //==========================================================================
    localparam [1:0] W_IDLE = 2'd0, W_SEND = 2'd1, W_B = 2'd2;

    reg [1:0]          wstate_q;
    reg [31:0]         waddr_q;
    reg [15:0]         stride_q;
    reg [31:0]         wbeat_q;                        // current 32-bit beat on W
    reg [4:0]          wleft_q;                        // beats left in current pixel
    reg [FIFO_AW:0]    pix_left_q;                     // extra pixels left in burst
    reg [FIFO_AW:0]    burst_pix_q;                    // total pixels in active burst
    reg [7:0]          awlen_q;
    reg                burst_contig_q;
    reg                awvalid_q, wvalid_q;

    wire        res_take  = res_valid_i && (wstate_q == W_IDLE);
    wire        w_pop_nxt = (wstate_q == W_SEND) && wvalid_q && m_wready &&
                            (wleft_q == 5'd0) && (pix_left_q != {(FIFO_AW+1){1'b0}});

    wire        contig_w  = (stride_q == LANES[15:0]);
    wire [12:0] wbytes_4k = 13'd4096 - {1'b0, waddr_q[11:0]};
    wire [12:0] wbytes_sh = wbytes_4k >> LANES_L2;
    wire [10:0] wpix_4k   = wbytes_sh[10:0];

    reg [10:0] wplan_pix;
    always @* begin
        if (!contig_w) begin
            wplan_pix = 11'd1;
        end else begin
            wplan_pix = {{(10-FIFO_AW){1'b0}}, res_count_i};
            if (wplan_pix > MAX_WR_PIX[10:0]) wplan_pix = MAX_WR_PIX[10:0];
            if (wplan_pix > wpix_4k)          wplan_pix = wpix_4k;
            if (wplan_pix == 11'd0)           wplan_pix = 11'd1;
        end
    end

    wire [8:0] wplan_beats = wplan_pix[8:0] * NB[8:0];
    wire [8:0] wplan_awlen = wplan_beats - 9'd1;
    wire       w_last_beat = (wleft_q == 5'd0) && (pix_left_q == {(FIFO_AW+1){1'b0}});
    wire       aw_rem_nxt  = awvalid_q & ~m_awready;
    wire       w_rem_nxt   = wvalid_q  & ~(m_wready & w_last_beat);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wstate_q  <= W_IDLE;
            awvalid_q <= 1'b0;
            wvalid_q  <= 1'b0;
        end else begin
            case (wstate_q)
                W_IDLE: begin
                    if (res_take) begin
                        awvalid_q <= 1'b1;
                        wvalid_q  <= 1'b1;
                        wstate_q  <= W_SEND;
                    end
                end
                W_SEND: begin
                    if (awvalid_q && m_awready) awvalid_q <= 1'b0;
                    if (wvalid_q && m_wready && w_last_beat) wvalid_q <= 1'b0;
                    if (!aw_rem_nxt && !w_rem_nxt) wstate_q <= W_B;
                end
                W_B: begin                              // m_bready = 1 in this state
                    if (m_bvalid) wstate_q <= W_IDLE;
                end
                default: wstate_q <= W_IDLE;
            endcase
        end
    end

    always @(posedge clk) begin
        if (st_start_i && wstate_q == W_IDLE) begin
            waddr_q  <= st_addr_i;
            stride_q <= st_stride_i;
        end else if (wstate_q == W_B && m_bvalid) begin
            waddr_q  <= waddr_q + (burst_contig_q
                        ? ({{(32-FIFO_AW-1-LANES_L2){1'b0}}, burst_pix_q, {LANES_L2{1'b0}}})
                        : {16'd0, stride_q});
        end

        if (res_take) begin
            awlen_q        <= wplan_awlen[7:0];
            burst_pix_q    <= wplan_pix[FIFO_AW:0];
            burst_contig_q <= contig_w;
            pix_left_q     <= wplan_pix[FIFO_AW:0] - {{FIFO_AW{1'b0}}, 1'b1};
            wleft_q        <= NB_M1;
        end else if (wstate_q == W_SEND && wvalid_q && m_wready) begin
            if (wleft_q == 5'd0) begin
                if (pix_left_q != {(FIFO_AW+1){1'b0}}) begin
                    pix_left_q <= pix_left_q - {{FIFO_AW{1'b0}}, 1'b1};
                    wleft_q    <= NB_M1;
                end
            end else begin
                wleft_q <= wleft_q - 5'd1;
            end
        end
    end

    // result word shifted out 32 bits at a time (data registers, no reset)
    generate
        if (NB > 1) begin : g_wshift
            reg [(NB-1)*32-1:0] wdata_sh_q;
            always @(posedge clk) begin
                if (res_take || w_pop_nxt) begin
                    wbeat_q    <= res_data_i[31:0];
                    wdata_sh_q <= res_data_i[LANES*8-1:32];
                end else if (wstate_q == W_SEND && wvalid_q && m_wready) begin
                    wbeat_q <= wdata_sh_q[31:0];
                    if (NB > 2) wdata_sh_q <= wdata_sh_q >> 32;
                end
            end
        end else begin : g_wsingle
            always @(posedge clk) begin
                if (res_take || w_pop_nxt) wbeat_q <= res_data_i[31:0];
            end
        end
    endgenerate

    assign m_awid      = {ID_W{1'b0}};
    assign m_awaddr    = waddr_q;
    assign m_awlen     = awlen_q;
    assign m_awsize    = 3'b010;
    assign m_awburst   = 2'b01;
    assign m_awvalid   = awvalid_q;
    assign m_wdata     = wbeat_q;
    assign m_wstrb     = 4'hF;
    assign m_wlast     = w_last_beat;
    assign m_wvalid    = wvalid_q;
    assign m_bready    = (wstate_q == W_B);
    assign res_ready_o = (wstate_q == W_IDLE) || w_pop_nxt;
    assign st_busy_o   = (wstate_q != W_IDLE);

    //==========================================================================
    // sticky error flag
    //==========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) err_o <= 1'b0;
        else if (clr_err_i) err_o <= 1'b0;
        else if ((rstate_q == R_R && m_rvalid && m_rresp[1]) ||
                 (wstate_q == W_B && m_bvalid && m_bresp[1]))
            err_o <= 1'b1;
    end

endmodule
