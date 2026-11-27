//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : mem_probe_top.v
//  Module      : mem_probe_top
//  Description : Tiny top used ONLY to check, in minutes, that Quartus maps
//                nexa_mem_1rw onto block RAM (16 KB RAM + 16 KB ROM).
//  Clock/Reset : clk
//  Version     : 1.0
//  Notes       : Set it as Top-level entity, run Analysis & Synthesis, expect
//                "Inferred altsyncram" messages and ~262 Kbit block memory
//                bits. Then set the top back to de10_top.
//------------------------------------------------------------------------------
`timescale 1ns/1ps
module mem_probe_top (
    input  wire        clk,
    input  wire        en,
    input  wire [3:0]  we,
    input  wire [11:0] addr,
    input  wire [31:0] wdata,
    output wire [31:0] rdata_ram,
    output wire [31:0] rdata_rom
);
    nexa_mem_1rw #(.ADDR_BITS(12), .READ_ONLY(0)) u_ram (
        .clk(clk), .en(en), .we(we), .addr(addr), .wdata(wdata), .rdata(rdata_ram));

    nexa_mem_1rw #(.ADDR_BITS(12), .READ_ONLY(1), .INIT_FILE("boot.hex")) u_rom (
        .clk(clk), .en(en), .we(4'b0000), .addr(addr), .wdata(32'd0), .rdata(rdata_rom));
endmodule
