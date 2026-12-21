//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_npu_core.v
//  Module      : nexa_npu_core
//  Description : Datapath of the NPU. Holds the local input / weight / bias
//                memories, fetches one tap per clock (one activation byte and
//                one weight per lane), feeds the MAC array, runs the
//                post-processing and queues the result words in a small FIFO.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.1
//  Memories    : IBUF  2**IBUF_AW bytes, 32-bit words, byte selected at read
//                WBUF  LANES/4 banks of 32 bits, 2**WBUF_AW entries per bank;
//                      one entry = the weights of all lanes for one tap
//                BBUF  LANES banks of 32 bits, 2**BBUF_AW entries; one entry =
//                      the biases of all lanes for one output group
//  Pipeline    : issue (cycle 0: addresses presented)
//                  -> memory registered output (cycle 1)
//                  -> byte select + weight register (cycle 2, MAC inputs)
//                  -> MAC array (3) -> post-processing (4)
//                  -> [optional 2x2 max-pool] -> result FIFO.
//  Notes       : - Load side: one shared 32-bit data bus (ld_wdata_i) and write
//                  enables per memory / bank; the controller writes words in
//                  the order they arrive from memory.
//                - Issue side: iss_iaddr_i is a BYTE address in IBUF, iss_waddr_i
//                  an entry address in WBUF. first/last mark a dot product.
//                - bias_rd_i with bias_raddr_i loads the bias vector of one
//                  group; it must be given at least 8 clocks before the first
//                  result of that group reaches the post stage (always true:
//                  one pixel takes at least 9 clocks to compute).
//                - The result FIFO has no full flag; the controller keeps the
//                  number of pixels in flight below FIFO_DEPTH.
//                - pool_en_i selects the fused 2x2 max-pool (static during a
//                  run). With pooling only every 4th conv word produces a FIFO
//                  entry; the others pulse res_drop_o so the controller can
//                  release the slot it reserved for them.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_npu_core #(
    parameter LANES    = 8,                 // multiple of 4
    parameter IBUF_AW  = 14,                // input buffer: 2**14 bytes
    parameter WBUF_AW  = 11,                // weight buffer: 2**11 taps
    parameter BBUF_AW  = 3,                 // bias buffer: 2**3 groups
    parameter FIFO_AW  = 3,                 // result FIFO: 2**3 words
    parameter LB_AW    = 7                  // pool line buffer: 2**7 words
) (
    input  wire                         clk,
    input  wire                         rst_n,

    // ---------------- load side (from the controller) ----------------
    input  wire [31:0]                  ld_wdata_i,
    input  wire                         ibuf_we_i,
    input  wire [IBUF_AW-3:0]           ibuf_waddr_i,
    input  wire [LANES/4-1:0]           wbuf_we_i,
    input  wire [WBUF_AW-1:0]           wbuf_waddr_i,
    input  wire [LANES-1:0]             bbuf_we_i,
    input  wire [BBUF_AW-1:0]           bbuf_waddr_i,

    // ---------------- issue side ----------------
    input  wire                         iss_valid_i,
    input  wire                         iss_first_i,
    input  wire                         iss_last_i,
    input  wire [IBUF_AW-1:0]           iss_iaddr_i,
    input  wire [WBUF_AW-1:0]           iss_waddr_i,

    // ---------------- group bias / quantisation ----------------
    input  wire                         bias_rd_i,
    input  wire [BBUF_AW-1:0]           bias_raddr_i,
    input  wire [4:0]                   shift_i,
    input  wire                         relu_i,

    // ---------------- fused max-pool ----------------
    input  wire                         pool_en_i,
    input  wire [7:0]                   pool_ow_i,       // conv output width
    input  wire                         pool_clr_i,      // restart position counters
    output wire                         res_drop_o,      // a conv word was absorbed

    // ---------------- results ----------------
    output wire                         res_valid_o,
    input  wire                         res_ready_i,
    output wire [LANES*8-1:0]           res_data_o,
    output wire [FIFO_AW:0]             res_count_o
);

    localparam NB = LANES / 4;

    //--------------------------------------------------------------------------
    // local memories
    //--------------------------------------------------------------------------
    wire [31:0]          ibuf_rd;
    wire [LANES*8-1:0]   wbuf_rd;
    wire [LANES*32-1:0]  bbuf_rd;

    nexa_ram_sdp #(.DATA_W(32), .ADDR_W(IBUF_AW-2)) u_ibuf (
        .clk(clk),
        .we_i(ibuf_we_i), .waddr_i(ibuf_waddr_i), .wdata_i(ld_wdata_i),
        .raddr_i(iss_iaddr_i[IBUF_AW-1:2]), .rdata_o(ibuf_rd)
    );

    genvar b, l;
    generate
        for (b = 0; b < NB; b = b + 1) begin : g_wbuf
            nexa_ram_sdp #(.DATA_W(32), .ADDR_W(WBUF_AW)) u_wbuf (
                .clk(clk),
                .we_i(wbuf_we_i[b]), .waddr_i(wbuf_waddr_i), .wdata_i(ld_wdata_i),
                .raddr_i(iss_waddr_i), .rdata_o(wbuf_rd[b*32 +: 32])
            );
        end
        for (l = 0; l < LANES; l = l + 1) begin : g_bbuf
            nexa_ram_sdp #(.DATA_W(32), .ADDR_W(BBUF_AW)) u_bbuf (
                .clk(clk),
                .we_i(bbuf_we_i[l]), .waddr_i(bbuf_waddr_i), .wdata_i(ld_wdata_i),
                .raddr_i(bias_raddr_i), .rdata_o(bbuf_rd[l*32 +: 32])
            );
        end
    endgenerate

    //--------------------------------------------------------------------------
    // fetch pipeline
    //--------------------------------------------------------------------------
    reg                  v0_q, f0_q, l0_q;          // cycle 1
    reg                  v1_q, f1_q, l1_q;          // cycle 2
    reg [1:0]            ia_lo_q;                   // byte lane of the activation
    reg [7:0]            act_q;
    reg [LANES*8-1:0]    wgt_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v0_q <= 1'b0; f0_q <= 1'b0; l0_q <= 1'b0;
            v1_q <= 1'b0; f1_q <= 1'b0; l1_q <= 1'b0;
        end else begin
            v0_q <= iss_valid_i; f0_q <= iss_first_i; l0_q <= iss_last_i;
            v1_q <= v0_q;        f1_q <= f0_q;        l1_q <= l0_q;
        end
    end

    always @(posedge clk) begin
        ia_lo_q <= iss_iaddr_i[1:0];
        case (ia_lo_q)
            2'd0:    act_q <= ibuf_rd[7:0];
            2'd1:    act_q <= ibuf_rd[15:8];
            2'd2:    act_q <= ibuf_rd[23:16];
            default: act_q <= ibuf_rd[31:24];
        endcase
        wgt_q <= wbuf_rd;
    end

    //--------------------------------------------------------------------------
    // MAC array
    //--------------------------------------------------------------------------
    wire [LANES*32-1:0] mac_acc;
    wire                mac_done;

    nexa_npu_mac_array #(.LANES(LANES), .DATA_W(8), .ACC_W(32)) u_mac (
        .clk(clk), .rst_n(rst_n),
        .valid_i(v1_q), .first_i(f1_q), .last_i(l1_q),
        .a_i(act_q), .w_i(wgt_q),
        .acc_o(mac_acc), .done_o(mac_done)
    );

    //--------------------------------------------------------------------------
    // group bias register
    //--------------------------------------------------------------------------
    reg                  bias_ld_q;
    reg [LANES*32-1:0]   bias_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) bias_ld_q <= 1'b0;
        else        bias_ld_q <= bias_rd_i;
    end

    always @(posedge clk) begin
        if (bias_ld_q) bias_q <= bbuf_rd;
    end

    //--------------------------------------------------------------------------
    // post-processing, optional max-pool and result FIFO
    //--------------------------------------------------------------------------
    wire [LANES*8-1:0] post_res;
    wire               post_valid;

    nexa_npu_post #(.LANES(LANES)) u_post (
        .clk(clk), .rst_n(rst_n),
        .valid_i(mac_done), .acc_i(mac_acc), .bias_i(bias_q),
        .shift_i(shift_i), .relu_i(relu_i),
        .res_o(post_res), .valid_o(post_valid)
    );

    wire               pool_valid;
    wire [LANES*8-1:0] pool_res;

    nexa_npu_pool #(.LANES(LANES), .LB_AW(LB_AW)) u_pool (
        .clk(clk), .rst_n(rst_n),
        .clr_i(pool_clr_i), .ow_i(pool_ow_i),
        .valid_i(post_valid & pool_en_i), .data_i(post_res),
        .valid_o(pool_valid), .data_o(pool_res), .drop_o(res_drop_o)
    );

    nexa_sync_fifo #(.DATA_W(LANES*8), .ADDR_W(FIFO_AW)) u_fifo (
        .clk(clk), .rst_n(rst_n),
        .wr_en_i(pool_en_i ? pool_valid : post_valid),
        .wr_data_i(pool_en_i ? pool_res : post_res),
        .rd_valid_o(res_valid_o), .rd_ready_i(res_ready_i), .rd_data_o(res_data_o),
        .count_o(res_count_o)
    );

endmodule
