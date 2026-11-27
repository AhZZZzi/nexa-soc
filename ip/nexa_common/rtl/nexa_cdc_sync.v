//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_cdc_sync.v
//  Module      : nexa_cdc_sync
//  Description : Multi-stage flip-flop synchroniser for clock domain crossing.
//                Only for signals that are safe to sample asynchronously:
//                single bits, toggles, or Gray-coded buses (1 bit changes).
//  Clock/Reset : clk (destination domain) / rst_n (async assert, active-low,
//                already synchronised to clk by the parent)
//  Version     : 1.1
//  Notes       : - Do NOT use for multi-bit binary buses.
//                - Output q_o is the last flop: no logic between stages.
//                - Vendor-neutral RTL. Tool-specific synchroniser marking is
//                  NOT done here but in the project constraints of each flow
//                  (FPGA: see fpga/<board>/ project file; ASIC: replace the
//                  body with the library synchroniser cell, ports unchanged).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_cdc_sync #(
    parameter WIDTH  = 1,
    parameter STAGES = 2                 // >= 2
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire [WIDTH-1:0] d_i,         // from the source domain
    output wire [WIDTH-1:0] q_o          // synchronised to clk
);

    reg [WIDTH*STAGES-1:0] sh_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) sh_q <= {(WIDTH*STAGES){1'b0}};
        else        sh_q <= {sh_q[WIDTH*(STAGES-1)-1:0], d_i};
    end

    assign q_o = sh_q[WIDTH*STAGES-1 -: WIDTH];

endmodule
