//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_mem_1rw.v
//  Module      : nexa_mem_1rw
//  Description : Synchronous memory, 1-cycle read latency, written in the
//                style FPGA tools map onto block RAM. RAM mode has byte
//                write enables (one 8-bit array per byte lane); ROM mode
//                (READ_ONLY=1) is a plain word array loaded from INIT_FILE.
//  Clock/Reset : clk (no reset)
//  Version     : 1.4
//  Notes       : - Read address is registered (raddr_q), array read is
//                  combinational from it: rdata holds while en = 0.
//                - One array per byte lane: this is the byte-enable style
//                  documented for Quartus / Vivado, no partial-word writes.
//                - RAM mode has no initial contents (INIT_FILE is ignored);
//                  ROM mode loads INIT_FILE with $readmemh.
//                - A read and a write never happen in the same cycle in this
//                  SoC (AXI wrapper does one transaction at a time).
//                - ASIC: replace this file with a wrapper around a SRAM / ROM
//                  macro, keeping the same ports.
//------------------------------------------------------------------------------
`timescale 1ns/1ps
module nexa_mem_1rw #(
    parameter DATA_W    = 32,
    parameter ADDR_BITS = 15,
    parameter INIT_FILE = "",
    parameter READ_ONLY = 0
) (
    input  wire                  clk,
    input  wire                  en,
    input  wire [DATA_W/8-1:0]   we,
    input  wire [ADDR_BITS-1:0]  addr,
    input  wire [DATA_W-1:0]     wdata,
    output wire [DATA_W-1:0]     rdata
);

    localparam DEPTH = 1 << ADDR_BITS;
    localparam LANES = DATA_W / 8;

    reg [ADDR_BITS-1:0] raddr_q;
    always @(posedge clk) begin
        if (en) raddr_q <= addr;
    end

    genvar b;
    generate
        if (READ_ONLY != 0) begin : g_rom
            reg [DATA_W-1:0] mem [0:DEPTH-1];
            if (INIT_FILE != "") begin : g_init
                initial $readmemh(INIT_FILE, mem);
            end
            assign rdata = mem[raddr_q];
        end else begin : g_ram
            for (b = 0; b < LANES; b = b + 1) begin : g_lane
                reg [7:0] lane [0:DEPTH-1];
                always @(posedge clk) begin
                    if (en && we[b]) lane[addr] <= wdata[b*8 +: 8];
                end
                assign rdata[b*8 +: 8] = lane[raddr_q];
            end
        end
    endgenerate

endmodule
