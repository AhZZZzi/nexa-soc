//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_npu_pool.v
//  Module      : nexa_npu_pool
//  Description : 2x2 max-pool, stride 2, fused behind the post-processing.
//                The conv results arrive in raster order, one word (LANES x INT8,
//                one pixel of one channel group) at a time. The unit pairs two
//                horizontal neighbours, keeps the row maximum in a line buffer
//                and, on the odd image row, emits the 2x2 maximum of every
//                channel (lane-wise signed max).
//  Clock/Reset : clk / rst_n (async assert, active-low). Only the control
//                registers are reset.
//  Version     : 1.0
//  Pipeline    : stage A (cycle of arrival): position counters and the line
//                buffer read address; stage B (next cycle): max and line
//                buffer write / result. All outputs are registers.
//  Notes       : - Floor pooling: an odd last column or an odd last row has no
//                  partner and is dropped, so the output is
//                  (OW/2) x (OH/2) pixels in raster order.
//                - Every input word ends as exactly one pulse: valid_o (a pooled
//                  word) or drop_o (absorbed, no output). The controller uses
//                  drop_o to release the result slot it reserved for that word.
//                - clr_i restarts the position counters (once per channel group).
//                - ow_i is the conv output width OW; the line buffer needs
//                  OW/2 <= 2**LB_AW entries (checked by the controller).
//                - The line buffer is a nexa_ram_sdp (swap for a macro in ASIC).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_npu_pool #(
    parameter LANES = 8,
    parameter LB_AW = 7                      // line buffer: 2**LB_AW words
) (
    input  wire                    clk,
    input  wire                    rst_n,

    input  wire                    clr_i,
    input  wire [7:0]              ow_i,

    input  wire                    valid_i,
    input  wire [LANES*8-1:0]      data_i,

    output reg                     valid_o,
    output reg  [LANES*8-1:0]      data_o,
    output reg                     drop_o
);

    //--------------------------------------------------------------------------
    // lane-wise signed maximum
    //--------------------------------------------------------------------------
    function [LANES*8-1:0] vmax;
        input [LANES*8-1:0] a;
        input [LANES*8-1:0] b;
        integer i;
        reg signed [7:0] x, y;
        begin
            for (i = 0; i < LANES; i = i + 1) begin
                x = a[i*8 +: 8];
                y = b[i*8 +: 8];
                vmax[i*8 +: 8] = (x > y) ? x : y;
            end
        end
    endfunction

    //--------------------------------------------------------------------------
    // stage A: position counters (advance on every accepted word)
    //--------------------------------------------------------------------------
    reg [7:0] ox_q;
    reg       oy_odd_q;

    wire last_col = (ox_q == (ow_i - 8'd1));

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ox_q     <= 8'd0;
            oy_odd_q <= 1'b0;
        end else if (clr_i) begin
            ox_q     <= 8'd0;
            oy_odd_q <= 1'b0;
        end else if (valid_i) begin
            if (last_col) begin
                ox_q     <= 8'd0;
                oy_odd_q <= ~oy_odd_q;
            end else begin
                ox_q     <= ox_q + 8'd1;
            end
        end
    end

    // line buffer read: the entry of the pair this word belongs to (safe for LB_AW >= 8)
    wire [7:0]          ox_half  = {1'b0, ox_q[7:1]};
    wire [LB_AW-1:0]    lb_raddr = ox_half[LB_AW-1:0];
    wire [LANES*8-1:0]  lb_rdata;

    //--------------------------------------------------------------------------
    // stage B
    //--------------------------------------------------------------------------
    reg                  v_q, odd_col_q, odd_row_q;
    reg [LB_AW-1:0]      pair_q;
    reg [LANES*8-1:0]    d_q, h_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v_q       <= 1'b0;
            odd_col_q <= 1'b0;
            odd_row_q <= 1'b0;
        end else begin
            v_q       <= valid_i;
            odd_col_q <= ox_q[0];
            odd_row_q <= oy_odd_q;
        end
    end

    always @(posedge clk) begin
        d_q    <= data_i;
        pair_q <= lb_raddr;
    end

    wire [LANES*8-1:0] row_max = vmax(h_q, d_q);          // max of the column pair
    wire               lb_we   = v_q & odd_col_q & ~odd_row_q;

    always @(posedge clk) begin
        if (v_q && !odd_col_q) h_q <= d_q;                // even column: remember it
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            valid_o <= 1'b0;
            drop_o  <= 1'b0;
        end else begin
            valid_o <= v_q & odd_col_q & odd_row_q;       // 2x2 window complete
            drop_o  <= v_q & ~(odd_col_q & odd_row_q);
        end
    end

    always @(posedge clk) begin
        data_o <= vmax(lb_rdata, row_max);
    end

    nexa_ram_sdp #(.DATA_W(LANES*8), .ADDR_W(LB_AW)) u_lb (
        .clk(clk),
        .we_i(lb_we), .waddr_i(pair_q), .wdata_i(row_max),
        .raddr_i(lb_raddr), .rdata_o(lb_rdata)
    );

endmodule
