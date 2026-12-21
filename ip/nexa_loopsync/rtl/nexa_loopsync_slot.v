//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_loopsync_slot.v
//  Module      : nexa_loopsync_slot
//  Description : Slot wrapper / integration template for nexa_apb_loopsync at
//                NEXA_APB_LOOPSYNC (slot 18, 0x4001_2000).
//  Version     : 1.0
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_loopsync_slot #(
    parameter CLK_HZ      = 50_000_000,
    parameter NUM_SRC     = 2,
    parameter CNT_W       = 20,
    parameter LAT_W       = 16,
    parameter HAS_PROF    = 1,
    parameter HAS_SUB_DIV = 1,
    parameter HAS_LOOP    = 1
) (
    input  wire               clk,
    input  wire               rst_n,

    input  wire               psel,
    input  wire               penable,
    input  wire               pwrite,
    input  wire [11:0]        paddr,
    input  wire [31:0]        pwdata,
    input  wire [3:0]         pstrb,
    output wire [31:0]        prdata,
    output wire               pready,
    output wire               pslverr,

    input  wire [NUM_SRC-1:0] drdy_i,
    input  wire               done_i,

    output wire               loop_trig_o,
    output wire               sub_trig_o,
    output wire               irq_o
);

    nexa_apb_loopsync #(
        .CLK_HZ      (CLK_HZ),
        .NUM_SRC     (NUM_SRC),
        .CNT_W       (CNT_W),
        .LAT_W       (LAT_W),
        .HAS_PROF    (HAS_PROF),
        .HAS_SUB_DIV (HAS_SUB_DIV),
        .HAS_LOOP    (HAS_LOOP)
    ) u_loopsync (
        .clk         (clk),
        .rst_n       (rst_n),
        .psel        (psel),
        .penable     (penable),
        .pwrite      (pwrite),
        .paddr       (paddr),
        .pwdata      (pwdata),
        .pstrb       (pstrb),
        .prdata      (prdata),
        .pready      (pready),
        .pslverr     (pslverr),
        .drdy_i      (drdy_i),
        .done_i      (done_i),
        .loop_trig_o (loop_trig_o),
        .sub_trig_o  (sub_trig_o),
        .irq_o       (irq_o)
    );

endmodule
