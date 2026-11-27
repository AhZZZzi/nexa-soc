//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_isp_unpack.v
//  Module      : nexa_isp_unpack
//  Description : Serialises the 32-bit camera words into single pixels, one
//                pixel per clock.
//                  FMT = 0 : Y8     4 pixels per word, first pixel in bits [7:0]
//                  FMT = 1 : RGB565 2 pixels per word, first pixel in bits [15:0]
//  Clock/Reset : clk / rst_n (async assert, active-low). Only the control
//                registers are reset.
//  Version     : 1.0
//  Pipeline    : the word is held in w_q; the pixel outputs are registers, so
//                the latency from take to the first pixel is 1 clock.
//  Notes       : - ready_o is high when the unit is empty or emits the last
//                  pixel of its word this clock, so words are accepted back to
//                  back and the output sustains one pixel per clock.
//                - px_eow_o marks the last pixel of a word, px_eof_o the last
//                  pixel of the word that carried in_last_i (end of frame).
//                - fmt_i must stay constant while a frame is processed.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_isp_unpack (
    input  wire         clk,
    input  wire         rst_n,

    input  wire         fmt_i,
    input  wire         in_valid_i,
    input  wire [31:0]  in_data_i,
    input  wire         in_last_i,
    output wire         ready_o,

    output reg          px_valid_o,
    output reg  [15:0]  px_data_o,
    output reg          px_eow_o,
    output reg          px_eof_o
);

    reg         busy_q;
    reg [1:0]   n_q;
    reg [31:0]  w_q;
    reg         wl_q;

    wire [1:0]  n_last   = fmt_i ? 2'd1 : 2'd3;
    wire        last_now = busy_q & (n_q == n_last);

    assign ready_o = ~busy_q | last_now;

    wire take = in_valid_i & ready_o;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy_q     <= 1'b0;
            n_q        <= 2'd0;
            px_valid_o <= 1'b0;
            px_eow_o   <= 1'b0;
            px_eof_o   <= 1'b0;
        end else begin
            px_valid_o <= busy_q;
            px_eow_o   <= last_now;
            px_eof_o   <= last_now & wl_q;
            if (take) begin
                busy_q <= 1'b1;
                n_q    <= 2'd0;
            end else if (last_now) begin
                busy_q <= 1'b0;
            end else if (busy_q) begin
                n_q    <= n_q + 2'd1;
            end
        end
    end

    always @(posedge clk) begin
        if (take) begin
            w_q  <= in_data_i;
            wl_q <= in_last_i;
        end
        if (fmt_i) px_data_o <= n_q[0] ? w_q[31:16] : w_q[15:0];
        else begin
            case (n_q)
                2'd0:    px_data_o <= {8'd0, w_q[7:0]};
                2'd1:    px_data_o <= {8'd0, w_q[15:8]};
                2'd2:    px_data_o <= {8'd0, w_q[23:16]};
                default: px_data_o <= {8'd0, w_q[31:24]};
            endcase
        end
    end

endmodule
