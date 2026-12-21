//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_icg.v
//  Module      : nexa_icg
//  Description : Portable Integrated Clock Gating (ICG) cell.
//                When HAS_ICG = 0 (FPGA / single-clock flow), passes clk_i
//                straight through without creating derived clocks.
//                When HAS_ICG = 1 (ASIC / OpenLane flow), uses a negative-level
//                latch + AND gate so the gated clock is completely glitch-free.
//                Replace the body of this module with a target PDK ICG cell
//                (e.g. sky130_fd_sc_hd__dlclkp / gf180mcu_*__icgtp) for tapeout.
//  Clock/Reset : clk_i (no reset needed; latch updates whenever clk_i = 0)
//  Version     : 1.0
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_icg #(
    parameter HAS_ICG = 1
) (
    input  wire clk_i,
    input  wire en_i,
    input  wire test_en_i,
    output wire gclk_o
);

    generate
        if (HAS_ICG != 0) begin : g_icg
            reg en_lat_q;
            wire en_eff = en_i | test_en_i;

            /* verilator lint_off LATCH */
            always @* begin
                if (!clk_i) en_lat_q = en_eff;
            end
            /* verilator lint_on LATCH */

            assign gclk_o = clk_i & en_lat_q;
        end else begin : g_bypass
            /* verilator lint_off UNUSEDSIGNAL */
            wire _unused_icg = &{1'b0, en_i, test_en_i};
            /* verilator lint_on UNUSEDSIGNAL */
            assign gclk_o = clk_i;
        end
    endgenerate

endmodule
