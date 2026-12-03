//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_adc_wdog.v
//  Module      : nexa_adc_wdog
//  Description : Window watchdog on ONE selected channel (e.g. battery
//                voltage). Raises a 1-clk pulse when a new result of that
//                channel is below lo_i (lo_o) or above hi_i (hi_o).
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.4
//  Notes       : Two unsigned compares per result, outputs registered.
//                To watch more channels, instantiate more copies (or keep
//                per-channel limit registers in the top) - no change here.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_adc_wdog #(
    parameter RES  = 12,
    parameter CH_W = 3
) (
    input  wire            clk,
    input  wire            rst_n,
    input  wire            en_i,
    input  wire [CH_W-1:0] ch_sel_i,
    input  wire [RES-1:0]  lo_i,
    input  wire [RES-1:0]  hi_i,

    input  wire            vld_i,
    input  wire [CH_W-1:0] ch_i,
    input  wire [RES-1:0]  data_i,

    output wire            lo_o,
    output wire            hi_o
);

    reg lo_q, hi_q;
    wire hit = en_i & vld_i & (ch_i == ch_sel_i);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lo_q <= 1'b0;
            hi_q <= 1'b0;
        end else begin
            lo_q <= hit & (data_i < lo_i);
            hi_q <= hit & (data_i > hi_i);
        end
    end

    assign lo_o = lo_q;
    assign hi_o = hi_q;

endmodule
