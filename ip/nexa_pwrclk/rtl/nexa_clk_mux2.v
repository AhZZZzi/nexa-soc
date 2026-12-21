//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_clk_mux2.v
//  Module      : nexa_clk_mux2
//  Description : Glitch-free 2:1 clock multiplexer (e.g. ref_clk <-> pll_clk).
//                When HAS_CLK_MUX = 0 (single-clock SoC / FPGA), selects clk0_i
//                directly with zero extra flops or derived clock trees.
//                When HAS_CLK_MUX = 1, breaks before making using dual-edge
//                synchronisers in each clock domain.
//  Clock/Reset : clk0_i, clk1_i / rst_n (async assert, selects clk0_i at reset)
//  Version     : 1.0
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_clk_mux2 #(
    parameter HAS_CLK_MUX = 1
) (
    input  wire rst_n,
    input  wire clk0_i,
    input  wire clk1_i,
    input  wire sel_i,
    output wire clk_o,
    output wire sel0_act_o,
    output wire sel1_act_o
);

    generate
        if (HAS_CLK_MUX != 0) begin : g_mux
            reg s0_d0_q, s0_d1_q;
            reg s1_d0_q, s1_d1_q;

            wire req0 = ~sel_i & ~s1_d1_q;
            wire req1 =  sel_i & ~s0_d1_q;

            always @(posedge clk0_i or negedge rst_n) begin
                if (!rst_n) s0_d0_q <= 1'b1;
                else        s0_d0_q <= req0;
            end
            always @(negedge clk0_i or negedge rst_n) begin
                if (!rst_n) s0_d1_q <= 1'b1;
                else        s0_d1_q <= s0_d0_q;
            end

            always @(posedge clk1_i or negedge rst_n) begin
                if (!rst_n) s1_d0_q <= 1'b0;
                else        s1_d0_q <= req1;
            end
            always @(negedge clk1_i or negedge rst_n) begin
                if (!rst_n) s1_d1_q <= 1'b0;
                else        s1_d1_q <= s1_d0_q;
            end

            assign clk_o      = (clk0_i & s0_d1_q) | (clk1_i & s1_d1_q);
            assign sel0_act_o = s0_d1_q;
            assign sel1_act_o = s1_d1_q;
        end else begin : g_bypass
            /* verilator lint_off UNUSEDSIGNAL */
            wire _unused_mux = &{1'b0, rst_n, clk1_i, sel_i};
            /* verilator lint_on UNUSEDSIGNAL */
            assign clk_o      = clk0_i;
            assign sel0_act_o = 1'b1;
            assign sel1_act_o = 1'b0;
        end
    endgenerate

endmodule
