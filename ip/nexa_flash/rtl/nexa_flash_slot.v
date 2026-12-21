//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_flash_slot.v
//  Module      : nexa_flash_slot
//  Description : Slot wrapper / integration template for nexa_apb_flash at
//                NEXA_APB_FLASH (slot 13, 0x4000_D000).
//  Version     : 1.0
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_flash_slot #(
    parameter CLK_HZ   = 50_000_000,
    parameter FIFO_AW  = 2,
    parameter NUM_CS   = 2,
    parameter HAS_LOOP = 1
) (
    input  wire              clk,
    input  wire              rst_n,

    input  wire              psel,
    input  wire              penable,
    input  wire              pwrite,
    input  wire [11:0]       paddr,
    input  wire [31:0]       pwdata,
    input  wire [3:0]        pstrb,
    output wire [31:0]       prdata,
    output wire              pready,
    output wire              pslverr,

    output wire              sck_o,
    output wire              mosi_o,
    output wire [NUM_CS-1:0] cs_n_o,
    input  wire              miso_i,

    output wire              irq_o
);

    nexa_apb_flash #(
        .CLK_HZ   (CLK_HZ),
        .FIFO_AW  (FIFO_AW),
        .NUM_CS   (NUM_CS),
        .HAS_LOOP (HAS_LOOP)
    ) u_flash (
        .clk     (clk),
        .rst_n   (rst_n),
        .psel    (psel),
        .penable (penable),
        .pwrite  (pwrite),
        .paddr   (paddr),
        .pwdata  (pwdata),
        .pstrb   (pstrb),
        .prdata  (prdata),
        .pready  (pready),
        .pslverr (pslverr),
        .sck_o   (sck_o),
        .mosi_o  (mosi_o),
        .cs_n_o  (cs_n_o),
        .miso_i  (miso_i),
        .irq_o   (irq_o)
    );

endmodule
