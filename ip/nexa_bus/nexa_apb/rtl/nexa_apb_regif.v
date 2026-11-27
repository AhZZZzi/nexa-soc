//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_apb_regif.v
//  Module      : nexa_apb_regif
//  Description : Reusable APB slave front-end. Turns APB into a simple
//                register bus (wr/rd pulse, addr, wdata, wstrb, rdata, err).
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Notes       : - Zero wait state: PREADY = 1.
//                - reg_rdata and reg_err are SAMPLED in the SETUP phase, so
//                  they must be combinational functions of reg_addr and
//                  reg_pwrite only (no side effects). PRDATA / PSLVERR then
//                  come straight from flops in the ACCESS phase.
//                - reg_wr / reg_rd are 1-cycle pulses in the ACCESS phase;
//                  use reg_rd for read side effects (FIFO pop, clear-on-read).
//------------------------------------------------------------------------------
`timescale 1ns/1ps
module nexa_apb_regif #(
    parameter ADDR_W = 12,
    parameter DATA_W = 32
) (
    input  wire                 clk,
    input  wire                 rst_n,

    input  wire                 psel,
    input  wire                 penable,
    input  wire                 pwrite,
    input  wire [ADDR_W-1:0]    paddr,
    input  wire [DATA_W-1:0]    pwdata,
    input  wire [DATA_W/8-1:0]  pstrb,
    output wire [DATA_W-1:0]    prdata,
    output wire                 pready,
    output wire                 pslverr,

    output wire                 reg_wr,
    output wire                 reg_rd,
    output wire                 reg_pwrite,
    output wire [ADDR_W-1:0]    reg_addr,
    output wire [DATA_W-1:0]    reg_wdata,
    output wire [DATA_W/8-1:0]  reg_wstrb,
    input  wire [DATA_W-1:0]    reg_rdata,
    input  wire                 reg_err
);

    wire setup  = psel & ~penable;
    wire access = psel &  penable;

    assign reg_wr     = access &  pwrite;
    assign reg_rd     = access & ~pwrite;
    assign reg_pwrite = pwrite;
    assign reg_addr   = paddr;
    assign reg_wdata  = pwdata;
    assign reg_wstrb  = pstrb;

    reg [DATA_W-1:0] prdata_q;
    reg              pslverr_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            prdata_q  <= {DATA_W{1'b0}};
            pslverr_q <= 1'b0;
        end else if (setup) begin
            prdata_q  <= reg_rdata;
            pslverr_q <= reg_err;
        end
    end

    assign prdata  = prdata_q;
    assign pslverr = pslverr_q;
    assign pready  = 1'b1;

endmodule
