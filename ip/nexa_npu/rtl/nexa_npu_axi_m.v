//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_npu_axi_m.v
//  Module      : nexa_npu_axi_m
//  Description : AXI4 master of the NPU with two independent engines:
//                  READ  : streams a block of 32-bit words from memory (INCR
//                          bursts of up to 16 beats, never crossing 4 KB) to
//                          the controller, used to load input, weights, bias.
//                  WRITE : takes one result word (LANES bytes) at a time from
//                          the result FIFO and writes it as one INCR burst of
//                          LANES/4 beats at st_addr, then adds st_stride.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Notes       : - rd_valid_o / rd_data_o are registered and never stall:
//                  the consumer must accept every word (the controller writes
//                  it straight into a local RAM).
//                - rd_done_o pulses together with the last word.
//                - rd_start_i / st_start_i are ignored while the engine is busy.
//                - Result addresses must be LANES-byte aligned (checked by the
//                  controller), so a write burst never crosses 4 KB.
//                - err_o is sticky; it is cleared by clr_err_i (pulse at the
//                  start of every run). It is set by any RRESP / BRESP other
//                  than OKAY.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_npu_axi_m #(
    parameter ID_W  = 4,
    parameter LANES = 8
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
    input  wire [16:0]          rd_words_i,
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
    output wire                 st_busy_o,

    // ---------------- status ----------------
    input  wire                 clr_err_i,
    output reg                  err_o
);

    localparam NB = LANES / 4;                         // beats per result word

    //==========================================================================
    // READ engine
    //==========================================================================
    localparam [1:0] R_IDLE = 2'd0, R_PLAN = 2'd1, R_AR = 2'd2, R_R = 2'd3;

    reg [1:0]  rstate_q;
    reg [31:0] raddr_q;
    reg [16:0] rrem_q;                                 // words left
    reg [4:0]  rbeats_q;                               // beats of the current burst
    reg        arvalid_q;

    wire [12:0] rbytes_4k = 13'd4096 - {1'b0, raddr_q[11:0]};
    wire [10:0] rwords_4k = rbytes_4k[12:2];           // 1 .. 1024

    reg [16:0] rplan;
    always @* begin
        rplan = rrem_q;
        if (rplan > 17'd16)                    rplan = 17'd16;
        if (rplan > {6'd0, rwords_4k})         rplan = {6'd0, rwords_4k};
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rstate_q   <= R_IDLE;
            raddr_q    <= 32'd0;
            rrem_q     <= 17'd0;
            rbeats_q   <= 5'd0;
            arvalid_q  <= 1'b0;
            rd_valid_o <= 1'b0;
            rd_done_o  <= 1'b0;
        end else begin
            rd_valid_o <= 1'b0;
            rd_done_o  <= 1'b0;
            case (rstate_q)
                R_IDLE: begin
                    if (rd_start_i && rd_words_i != 17'd0) begin
                        raddr_q  <= rd_addr_i;
                        rrem_q   <= rd_words_i;
                        rstate_q <= R_PLAN;
                    end
                end
                R_PLAN: begin
                    rbeats_q  <= rplan[4:0];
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
                            raddr_q <= raddr_q + {25'd0, rbeats_q, 2'b00};
                            rrem_q  <= rrem_q - {12'd0, rbeats_q};
                            if (rrem_q == {12'd0, rbeats_q}) begin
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
        if (rstate_q == R_R && m_rvalid) rd_data_o <= m_rdata;
    end

    assign m_arid    = {ID_W{1'b0}};
    assign m_araddr  = raddr_q;
    assign m_arlen   = {3'd0, rbeats_q} - 8'd1;
    assign m_arsize  = 3'b010;
    assign m_arburst = 2'b01;
    assign m_arvalid = arvalid_q;
    assign m_rready  = (rstate_q == R_R);
    assign rd_busy_o = (rstate_q != R_IDLE);

    //==========================================================================
    // WRITE engine
    //==========================================================================
    localparam [1:0] W_IDLE = 2'd0, W_AW = 2'd1, W_W = 2'd2, W_B = 2'd3;

    reg [1:0]          wstate_q;
    reg [31:0]         waddr_q;
    reg [15:0]         stride_q;
    reg [LANES*8-1:0]  wdata_sh_q;                     // remaining words, shifted
    reg [31:0]         wbeat_q;                        // word on the W channel
    reg [4:0]          wleft_q;                        // beats still to send after this
    reg                awvalid_q, wvalid_q;

    wire res_take = res_valid_i && (wstate_q == W_IDLE);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wstate_q  <= W_IDLE;
            waddr_q   <= 32'd0;
            stride_q  <= 16'd0;
            wleft_q   <= 5'd0;
            awvalid_q <= 1'b0;
            wvalid_q  <= 1'b0;
        end else begin
            if (st_start_i && wstate_q == W_IDLE) begin
                waddr_q  <= st_addr_i;
                stride_q <= st_stride_i;
            end
            case (wstate_q)
                W_IDLE: begin
                    if (res_take) begin
                        awvalid_q <= 1'b1;
                        wleft_q   <= NB - 1;
                        wstate_q  <= W_AW;
                    end
                end
                W_AW: begin
                    if (awvalid_q && m_awready) begin
                        awvalid_q <= 1'b0;
                        wvalid_q  <= 1'b1;
                        wstate_q  <= W_W;
                    end
                end
                W_W: begin
                    if (wvalid_q && m_wready) begin
                        if (wleft_q == 5'd0) begin
                            wvalid_q <= 1'b0;
                            wstate_q <= W_B;
                        end else begin
                            wleft_q  <= wleft_q - 5'd1;
                        end
                    end
                end
                W_B: begin                              // m_bready = 1 in this state
                    if (m_bvalid) begin
                        waddr_q  <= waddr_q + {16'd0, stride_q};
                        wstate_q <= W_IDLE;
                    end
                end
            endcase
        end
    end

    // result word shifted out 32 bits at a time (data registers, no reset)
    always @(posedge clk) begin
        if (res_take) begin
            wbeat_q    <= res_data_i[31:0];
            wdata_sh_q <= res_data_i >> 32;
        end else if (wstate_q == W_W && wvalid_q && m_wready) begin
            wbeat_q    <= wdata_sh_q[31:0];
            wdata_sh_q <= wdata_sh_q >> 32;
        end
    end

    assign m_awid    = {ID_W{1'b0}};
    assign m_awaddr  = waddr_q;
    assign m_awlen   = NB - 1;
    assign m_awsize  = 3'b010;
    assign m_awburst = 2'b01;
    assign m_awvalid = awvalid_q;
    assign m_wdata   = wbeat_q;
    assign m_wstrb   = 4'hF;
    assign m_wlast   = (wleft_q == 5'd0);
    assign m_wvalid  = wvalid_q;
    assign m_bready  = (wstate_q == W_B);
    assign res_ready_o = (wstate_q == W_IDLE);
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
