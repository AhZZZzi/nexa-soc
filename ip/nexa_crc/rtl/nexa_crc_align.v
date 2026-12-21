//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_crc_align.v
//  Module      : nexa_crc_align
//  Description : Everything that depends on the CRC width, in one place:
//                  - left-justify POLY and INIT (W-bit value -> bits [31:32-W])
//                  - format the result: right-align, or reflect, then XOR, then mask
//                Width W = 8 * (wsel_i + 1): 8, 16, 24 or 32 bits.
//  Clock/Reset : none (purely combinational)
//  Version     : 1.0
//  Notes       : - Bits of POLY / INIT / XOROUT above the width are ignored.
//                - Reflecting a LEFT-justified word with a plain 32-bit bit-reverse
//                  gives the reflected W-bit value already right-aligned.
//                - Only 4:1 muxes (no barrel shifter): cheap and layout friendly.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_crc_align (
    input  wire [1:0]  wsel_i,          // width = 8*(wsel_i+1)
    input  wire        refout_i,
    input  wire [31:0] poly_i,          // right-aligned, as software writes them
    input  wire [31:0] init_i,
    input  wire [31:0] xorout_i,
    input  wire [31:0] crc_i,           // left-justified running CRC

    output wire [31:0] poly_j_o,
    output wire [31:0] init_j_o,
    output wire [31:0] res_o            // final right-aligned result
);

    function [31:0] rev32;
        input [31:0] x;
        integer i;
        begin
            for (i = 0; i < 32; i = i + 1) rev32[31-i] = x[i];
        end
    endfunction

    reg [31:0] pj, ij, plain, mask;

    always @* begin
        case (wsel_i)
            2'd0: begin
                pj    = {poly_i[7:0],  24'd0};
                ij    = {init_i[7:0],  24'd0};
                plain = {24'd0, crc_i[31:24]};
                mask  = 32'h0000_00FF;
            end
            2'd1: begin
                pj    = {poly_i[15:0], 16'd0};
                ij    = {init_i[15:0], 16'd0};
                plain = {16'd0, crc_i[31:16]};
                mask  = 32'h0000_FFFF;
            end
            2'd2: begin
                pj    = {poly_i[23:0], 8'd0};
                ij    = {init_i[23:0], 8'd0};
                plain = {8'd0, crc_i[31:8]};
                mask  = 32'h00FF_FFFF;
            end
            default: begin
                pj    = poly_i;
                ij    = init_i;
                plain = crc_i;
                mask  = 32'hFFFF_FFFF;
            end
        endcase
    end

    wire [31:0] pre = refout_i ? rev32(crc_i) : plain;

    assign poly_j_o = pj;
    assign init_j_o = ij;
    assign res_o    = (pre ^ xorout_i) & mask;

endmodule
