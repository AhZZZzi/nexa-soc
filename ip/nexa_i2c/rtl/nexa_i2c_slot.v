//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_i2c_slot.v
//  Module      : nexa_i2c_slot
//  Description : Plug-in wrapper that places nexa_apb_i2c on ONE slot of the
//                32-slot APB bus (slot 21 = NEXA_APB_I2C by default).
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Notes       : No logic of its own: only wiring and vector shifts.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_i2c_slot #(
    parameter NUM_SLOTS = 32,
    parameter SLOT      = 21,           // NEXA_APB_I2C
    parameter CLK_HZ    = 50_000_000,
    parameter FIFO_AW   = 3,
    parameter HAS_TMO   = 1,
    parameter HAS_LOOP  = 1
) (
    input  wire                     clk,
    input  wire                     rst_n,

    // APB bus as exported by the SoC (slave side)
    input  wire [NUM_SLOTS-1:0]     apb_psel_i,
    input  wire                     apb_penable_i,
    input  wire                     apb_pwrite_i,
    input  wire [11:0]              apb_paddr_i,
    input  wire [31:0]              apb_pwdata_i,
    input  wire [3:0]               apb_pstrb_i,

    // Responses positioned at bit/slot SLOT
    output wire [NUM_SLOTS-1:0]     apb_pready_o,
    output wire [NUM_SLOTS-1:0]     apb_pslverr_o,
    output wire [NUM_SLOTS*32-1:0]  apb_prdata_o,

    // Open-drain I2C pins
    output wire                     scl_oe_o,
    output wire                     sda_oe_o,
    input  wire                     scl_i,
    input  wire                     sda_i,

    // Interrupt -> PLIC
    output wire                     irq_o
);

    wire [31:0] prdata;
    wire        pready, pslverr;

    nexa_apb_i2c #(
        .CLK_HZ(CLK_HZ),
        .FIFO_AW(FIFO_AW),
        .HAS_TMO(HAS_TMO),
        .HAS_LOOP(HAS_LOOP)
    ) u_i2c (
        .clk(clk),
        .rst_n(rst_n),
        .psel(apb_psel_i[SLOT]),
        .penable(apb_penable_i),
        .pwrite(apb_pwrite_i),
        .paddr(apb_paddr_i),
        .pwdata(apb_pwdata_i),
        .pstrb(apb_pstrb_i),
        .prdata(prdata),
        .pready(pready),
        .pslverr(pslverr),
        .scl_oe_o(scl_oe_o),
        .sda_oe_o(sda_oe_o),
        .scl_i(scl_i),
        .sda_i(sda_i),
        .irq_o(irq_o)
    );

    assign apb_pready_o  = {{(NUM_SLOTS-1){1'b0}}, pready}  << SLOT;
    assign apb_pslverr_o = {{(NUM_SLOTS-1){1'b0}}, pslverr} << SLOT;
    assign apb_prdata_o  = {{(NUM_SLOTS*32-32){1'b0}}, prdata} << (SLOT*32);

endmodule
