//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_isp_gray.v
//  Module      : nexa_isp_gray
//  Description : Pixel to 8-bit grey level.
//                  FMT = 0 : Y8 pixel, passed through (the Y of a YUV sensor
//                            is already grey)
//                  FMT = 1 : RGB565, Y = (77*R + 150*G + 29*B + 128) >> 8 with
//                            R, G, B expanded to 8 bits by bit replication
//  Clock/Reset : clk / rst_n (async assert, active-low). Only the valid /
//                marker registers are reset.
//  Version     : 1.0
//  Pipeline    : 2 stages for both formats (the Y8 path is delayed to match):
//                  S1 products (RGB565)   S2 sum, rounding, shift
//  Notes       : The weights 77/150/29 sum to 256, so a white pixel gives
//                exactly 255 and no clamp is needed.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_isp_gray (
    input  wire         clk,
    input  wire         rst_n,

    input  wire         fmt_i,
    input  wire         px_valid_i,
    input  wire [15:0]  px_data_i,
    input  wire         px_eow_i,
    input  wire         px_eof_i,

    output reg          g_valid_o,
    output reg  [7:0]   g_data_o,
    output reg          g_eow_o,
    output reg          g_eof_o
);

    wire [7:0] r8 = {px_data_i[15:11], px_data_i[15:13]};
    wire [7:0] g8 = {px_data_i[10:5],  px_data_i[10:9]};
    wire [7:0] b8 = {px_data_i[4:0],   px_data_i[4:2]};

    reg         v1_q, w1_q, f1_q;
    reg [7:0]   y1_q;
    reg [15:0]  pr_q, pg_q, pb_q;
    reg [7:0]   y2_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v1_q <= 1'b0; w1_q <= 1'b0; f1_q <= 1'b0;
            g_valid_o <= 1'b0; g_eow_o <= 1'b0; g_eof_o <= 1'b0;
        end else begin
            v1_q <= px_valid_i; w1_q <= px_eow_i; f1_q <= px_eof_i;
            g_valid_o <= v1_q;  g_eow_o <= w1_q;  g_eof_o <= f1_q;
        end
    end

    wire [16:0] sum = {1'b0, pr_q} + {1'b0, pg_q} + {1'b0, pb_q} + 17'd128;

    always @(posedge clk) begin
        y1_q <= px_data_i[7:0];
        pr_q <= r8 * 8'd77;
        pg_q <= g8 * 8'd150;
        pb_q <= b8 * 8'd29;
        g_data_o <= fmt_i ? sum[15:8] : y1_q;
    end

endmodule
