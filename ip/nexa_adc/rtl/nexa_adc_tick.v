//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_adc_tick.v
//  Module      : nexa_adc_tick
//  Description : Clock-enable generator for the ADC engine. One tick every
//                (div_i + 1) clk cycles while en_i = 1. The ADC logic runs on
//                clk and only advances on tick_o: no derived clock, no extra
//                clock domain (ASIC: one clock tree, one CTS target).
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.4
//  Notes       : - Down counter reloaded with div_i: the only decode is
//                  "cnt == 0" (cheaper than a magnitude compare).
//                - div_i = 0 -> tick every clock.
//                - A new div_i takes effect at the next reload, so changing it
//                  while running can never make the counter run away.
//                - While en_i = 0 the counter is preloaded, so the first tick
//                  comes (div_i + 1) clk after en_i rises.
//                - tick_o is a registered 1-clk pulse.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_adc_tick #(
    parameter DIV_W = 8
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire             en_i,
    input  wire [DIV_W-1:0] div_i,
    output wire             tick_o
);

    reg [DIV_W-1:0] cnt_q;
    reg             tick_q;

    wire hit = (cnt_q == {DIV_W{1'b0}});

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt_q  <= {DIV_W{1'b0}};
            tick_q <= 1'b0;
        end else if (!en_i) begin
            cnt_q  <= div_i;
            tick_q <= 1'b0;
        end else begin
            tick_q <= hit;
            cnt_q  <= hit ? div_i : cnt_q - {{(DIV_W-1){1'b0}}, 1'b1};
        end
    end

    assign tick_o = tick_q;

endmodule
