//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_crc_slot.v
//  Module      : nexa_crc_slot
//  Description : Plug-in wrapper that puts nexa_apb_crc on ONE slot of the
//                32-slot APB bus. Takes the bus as the SoC exports it (one-hot
//                PSEL vector, shared PADDR/PWDATA/...) and returns PREADY /
//                PSLVERR / PRDATA vectors with the slot's response already at
//                bit SLOT, zeros elsewhere (OR them with the other slots').
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Notes       : Integration = 1 instance + OR the three vectors into the
//                existing ext_pready / ext_pslverr / ext_prdata of the board
//                top. SLOT must also be set in NEXA_APB_SLOT_EN when the block
//                is merged, otherwise the mux prunes the slot.
//                No logic of its own: only wiring and shifts.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_crc_slot #(
    parameter NUM_SLOTS = 32,
    parameter SLOT      = 20,           // NEXA_APB_CRC
    parameter FIFO_AW   = 1,
    parameter UNROLL    = 4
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

    // responses, already positioned at bit/slot SLOT
    output wire [NUM_SLOTS-1:0]     apb_pready_o,
    output wire [NUM_SLOTS-1:0]     apb_pslverr_o,
    output wire [NUM_SLOTS*32-1:0]  apb_prdata_o
);

    wire [31:0] prdata;
    wire        pready, pslverr;

    nexa_apb_crc #(.FIFO_AW(FIFO_AW), .UNROLL(UNROLL)) u_crc (
        .clk(clk), .rst_n(rst_n),
        .psel(apb_psel_i[SLOT]), .penable(apb_penable_i), .pwrite(apb_pwrite_i),
        .paddr(apb_paddr_i), .pwdata(apb_pwdata_i), .pstrb(apb_pstrb_i),
        .prdata(prdata), .pready(pready), .pslverr(pslverr)
    );

    assign apb_pready_o  = {{(NUM_SLOTS-1){1'b0}}, pready}  << SLOT;
    assign apb_pslverr_o = {{(NUM_SLOTS-1){1'b0}}, pslverr} << SLOT;
    assign apb_prdata_o  = {{(NUM_SLOTS*32-32){1'b0}}, prdata} << (SLOT*32);

endmodule
