//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_npu_post.v
//  Module      : nexa_npu_post
//  Description : Post-processing of the MAC array: for every lane
//                  y = acc + bias
//                  y = (y + round) >>> shift        (arithmetic shift)
//                  y = relu ? max(y, 0) : y
//                  y = saturate(y, -128 .. 127)     (INT8)
//                One result word (LANES x INT8) per input word.
//  Clock/Reset : clk / rst_n (async assert, active-low). Only the valid chain
//                is reset.
//  Version     : 1.0
//  Pipeline    : 4 registered stages, one word per clock, latency 4:
//                  S1 add bias    S2 add rounding   S3 shift   S4 relu+saturate
//  Notes       : - round = 1 << (shift - 1) for shift > 0, 0 for shift = 0
//                  (round half up, in the signed domain).
//                - shift_i / relu_i / bias_i must stay constant while words are
//                  in flight (the controller changes them only between layers
//                  or groups, after the pipeline has drained).
//                - res_o[8*l +: 8] is lane l; data registers are not reset, so
//                  qualify res_o with valid_o.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_npu_post #(
    parameter LANES = 8
) (
    input  wire                    clk,
    input  wire                    rst_n,

    input  wire                    valid_i,
    input  wire [LANES*32-1:0]     acc_i,
    input  wire [LANES*32-1:0]     bias_i,
    input  wire [4:0]              shift_i,
    input  wire                    relu_i,

    output wire [LANES*8-1:0]      res_o,
    output wire                    valid_o
);

    //--------------------------------------------------------------------------
    // valid chain
    //--------------------------------------------------------------------------
    reg v1_q, v2_q, v3_q, v4_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v1_q <= 1'b0; v2_q <= 1'b0; v3_q <= 1'b0; v4_q <= 1'b0;
        end else begin
            v1_q <= valid_i;
            v2_q <= v1_q;
            v3_q <= v2_q;
            v4_q <= v3_q;
        end
    end
    assign valid_o = v4_q;

    //--------------------------------------------------------------------------
    // rounding constant (shift_i is static while data is in flight)
    //--------------------------------------------------------------------------
    wire signed [31:0] rnd = (shift_i == 5'd0) ? 32'sd0
                                               : (32'sd1 <<< (shift_i - 5'd1));

    //--------------------------------------------------------------------------
    // lanes (S3 compresses upper bits [31:7] to {sign, inrange} -> -22 FFs/lane)
    //--------------------------------------------------------------------------
    genvar l;
    generate
        for (l = 0; l < LANES; l = l + 1) begin : g_lane
            reg signed [31:0] s1_q, s2_q;
            reg        [7:0]  s3_lo_q, s4_q;
            reg               s3_sign_q, s3_inrange_q;

            wire signed [31:0] sh_w      = s2_q >>> shift_i;
            wire               hi_all0_w = ~|sh_w[30:7];
            wire               hi_all1_w =  &sh_w[30:7];

            always @(posedge clk) begin
                s1_q         <= $signed(acc_i[l*32 +: 32]) + $signed(bias_i[l*32 +: 32]);
                s2_q         <= s1_q + rnd;
                s3_lo_q      <= sh_w[7:0];
                s3_sign_q    <= sh_w[31];
                s3_inrange_q <= sh_w[31] ? hi_all1_w : hi_all0_w;
                if (relu_i && s3_sign_q) s4_q <= 8'd0;
                else if (!s3_inrange_q)  s4_q <= s3_sign_q ? 8'h80 : 8'd127;
                else                     s4_q <= s3_lo_q;
            end

            assign res_o[l*8 +: 8] = s4_q;
        end
    endgenerate

endmodule
