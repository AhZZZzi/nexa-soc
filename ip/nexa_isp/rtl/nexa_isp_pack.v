//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_isp_pack.v
//  Module      : nexa_isp_pack
//  Description : Packs output pixels into 32-bit words (4 pixels per word,
//                first pixel in bits [7:0]) and marks the last word of the
//                frame. Optionally converts unsigned grey (0..255) to signed
//                INT8 (value - 128) for the NPU.
//  Clock/Reset : clk / rst_n (async assert, active-low). Only the control
//                registers are reset.
//  Version     : 1.0
//  Notes       : - plast_i (last pixel of the frame) pushes the word that holds
//                  it, padded with zeros, with wr_data_o[32] = 1.
//                - flush_i (no pixel in the same clock) pushes whatever is
//                  pending as the last word of a SHORT frame; with nothing
//                  pending it pushes one zero word, so the downstream stream
//                  always ends with a tlast.
//                - Outputs are registers: wr_en_o with {last, data[31:0]}.
//                - signed_i is the unsigned-to-signed conversion (XOR 0x80);
//                  the zero padding is not converted.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_isp_pack (
    input  wire         clk,
    input  wire         rst_n,

    input  wire         clr_i,          // new frame: drop any pending pixels
    input  wire         signed_i,

    input  wire         pv_i,
    input  wire [7:0]   pd_i,
    input  wire         plast_i,
    input  wire         flush_i,

    output reg          wr_en_o,
    output reg  [32:0]  wr_data_o
);

    reg [31:0] sh_q;                                   // pixels collected so far
    reg [1:0]  cnt_q;

    wire [7:0]  b      = pd_i ^ {signed_i, 7'd0};
    wire [31:0] word_n = sh_q | ({24'd0, b} << {cnt_q, 3'b000});
    wire        push   = pv_i & ((cnt_q == 2'd3) | plast_i);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt_q   <= 2'd0;
            wr_en_o <= 1'b0;
        end else begin
            wr_en_o <= ~clr_i & (push | (flush_i & ~pv_i));
            if (clr_i || push || flush_i) cnt_q <= 2'd0;
            else if (pv_i)                cnt_q <= cnt_q + 2'd1;
        end
    end

    always @(posedge clk) begin
        if (clr_i || push || flush_i) sh_q <= 32'd0;
        else if (pv_i)                sh_q <= word_n;
        wr_data_o <= pv_i ? {plast_i, word_n} : {1'b1, sh_q};
    end

endmodule
