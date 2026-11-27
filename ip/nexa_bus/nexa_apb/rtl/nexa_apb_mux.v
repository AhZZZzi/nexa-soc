//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_apb_mux.v
//  Module      : nexa_apb_mux
//  Description : APB response mux (PRDATA / PREADY / PSLVERR) selected by the
//                one-hot PSEL bus. Unpopulated slots are pruned via SLOT_EN.
//  Clock/Reset : none (purely combinational, PSEL comes from flops)
//  Version     : 1.0
//  Notes       : - Flat AND-OR structure, no priority chain.
//                - Slots with SLOT_EN=0 need no tie-off at the instance.
//                - No flop inside: PREADY must stay cycle-accurate.
//                  Peripherals register PRDATA themselves (see regif).
//------------------------------------------------------------------------------
`timescale 1ns/1ps
`include "nexa_addr_map.vh"

module nexa_apb_mux #(
    parameter NUM_SLOTS = `NEXA_APB_NUM_SLOTS,
    parameter DATA_W    = 32,
    parameter [NUM_SLOTS-1:0] SLOT_EN = `NEXA_APB_SLOT_EN
) (
    input  wire [NUM_SLOTS-1:0]         psel,
    input  wire [NUM_SLOTS-1:0]         pready_i,
    input  wire [NUM_SLOTS-1:0]         pslverr_i,
    input  wire [NUM_SLOTS*DATA_W-1:0]  prdata_i,

    output wire                         pready_o,
    output wire                         pslverr_o,
    output wire [DATA_W-1:0]            prdata_o
);

    wire [NUM_SLOTS-1:0] sel_en = psel & SLOT_EN;

    wire [NUM_SLOTS-1:0]        rdy_g;
    wire [NUM_SLOTS-1:0]        err_g;
    wire [NUM_SLOTS*DATA_W-1:0] dat_g;

    genvar k;
    generate
        for (k = 0; k < NUM_SLOTS; k = k + 1) begin : g_slot
            if (SLOT_EN[k]) begin : g_on
                assign rdy_g[k] = sel_en[k] & pready_i[k];
                assign err_g[k] = sel_en[k] & pslverr_i[k];
                assign dat_g[k*DATA_W +: DATA_W] =
                       prdata_i[k*DATA_W +: DATA_W] & {DATA_W{sel_en[k]}};
            end else begin : g_off
                assign rdy_g[k] = 1'b0;
                assign err_g[k] = 1'b0;
                assign dat_g[k*DATA_W +: DATA_W] = {DATA_W{1'b0}};
            end
        end
    endgenerate

    reg [DATA_W-1:0] dat_or;
    integer          i;
    always @* begin
        dat_or = {DATA_W{1'b0}};
        for (i = 0; i < NUM_SLOTS; i = i + 1)
            dat_or = dat_or | dat_g[i*DATA_W +: DATA_W];
    end

    // nothing populated selected -> answer ready (never hang the bridge)
    wire any_sel = |sel_en;

    assign prdata_o  = dat_or;
    assign pslverr_o = |err_g;
    assign pready_o  = any_sel ? (|rdy_g) : 1'b1;

endmodule
