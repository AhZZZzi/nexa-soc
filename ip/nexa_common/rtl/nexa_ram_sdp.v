//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_ram_sdp.v
//  Module      : nexa_ram_sdp
//  Description : Simple dual-port RAM: one write port, one read port, one
//                clock, registered read data (1-cycle read latency).
//  Clock/Reset : clk (no reset: memories are not reset)
//  Version     : 1.0
//  Notes       : - rdata shows the word addressed in the previous cycle. A read
//                  of the address that is written in the same cycle returns
//                  the OLD word.
//                - Plain array with one write block: FPGA tools infer block RAM,
//                  ASIC flows replace this module with an SRAM macro (same
//                  ports) without touching the users.
//                - Contents are X in simulation until written.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_ram_sdp #(
    parameter DATA_W = 32,
    parameter ADDR_W = 10
) (
    input  wire                clk,

    input  wire                we_i,
    input  wire [ADDR_W-1:0]   waddr_i,
    input  wire [DATA_W-1:0]   wdata_i,

    input  wire [ADDR_W-1:0]   raddr_i,
    output reg  [DATA_W-1:0]   rdata_o
);

    reg [DATA_W-1:0] mem [0:(1<<ADDR_W)-1];

    always @(posedge clk) begin
        if (we_i) mem[waddr_i] <= wdata_i;
        rdata_o <= mem[raddr_i];
    end

endmodule
