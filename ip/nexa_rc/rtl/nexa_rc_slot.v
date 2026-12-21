//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_rc_slot.v
//  Module      : nexa_rc_slot
//  Description : Plug-in wrapper that puts nexa_apb_rc on ONE slot of the
//                32-slot APB bus. Takes the bus as the SoC exports it (one-hot
//                PSEL vector, shared PADDR/PWDATA/...) and returns PREADY /
//                PSLVERR / PRDATA vectors with the slot's response already at
//                bit SLOT, zeros elsewhere (OR them with the other slots').
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Notes       : Integration = 1 instance + OR the three vectors into the
//                existing ext_pready / ext_pslverr / ext_prdata of the board
//                top. SLOT (NEXA_APB_RC = 14, 0x4000_E000) must also be set in
//                NEXA_APB_SLOT_EN when the block is merged, otherwise the mux
//                prunes the slot.
//                The RC outputs go to the failsafe block:
//                  rc_frame_o   -> nexa_apb_failsafe alive_i[<RC heartbeat>]
//                  rc_arm_o     -> rc_arm_i
//                  rc_thr_low_o -> thr_low_i
//                No logic of its own: only wiring and shifts.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_rc_slot #(
    parameter NUM_SLOTS   = 32,
    parameter SLOT        = 14,           // NEXA_APB_RC
    parameter CLK_HZ      = 50000000,
    parameter NCH         = 8,
    parameter CH_W        = 12,
    parameter AGE_W       = 10,
    parameter CNT_W       = 8,
    parameter SBUS_EN     = 1,
    parameter PPM_EN      = 1,
    parameter HAS_DIAG    = 1,
    parameter HAS_SW      = 1,
    parameter BAUD_REG    = 0,
    parameter MS_EXT      = 0,
    parameter APB_LIGHT   = 0,
    parameter SYNC_STAGES = 2,
    parameter TOUT_RST    = 100,
    parameter SYNC_RST    = 3000,
    parameter TH_W        = 16,
    parameter PPM_SHIFT   = 0,
    parameter SYNC_REG    = 1,
    parameter SYNC_POW    = 11,
    parameter RD16        = 0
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
    output wire [NUM_SLOTS*32-1:0]  apb_prdata_o,

    // RC pin, optional 1 ms tick, and the results
    input  wire                     rc_in_i,
    input  wire                     tick_ms_i,
    output wire                     rc_valid_o,
    output wire                     rc_failsafe_o,
    output wire                     rc_frame_o,
    output wire                     rc_arm_o,
    output wire                     rc_thr_low_o,
    output wire [NCH*CH_W-1:0]      rc_data_o
);

    wire [31:0] prdata;
    wire        pready, pslverr;

    nexa_apb_rc #(
        .CLK_HZ(CLK_HZ), .NCH(NCH), .CH_W(CH_W), .AGE_W(AGE_W), .CNT_W(CNT_W),
        .SBUS_EN(SBUS_EN), .PPM_EN(PPM_EN), .HAS_DIAG(HAS_DIAG), .HAS_SW(HAS_SW),
        .BAUD_REG(BAUD_REG), .MS_EXT(MS_EXT), .APB_LIGHT(APB_LIGHT),
        .SYNC_STAGES(SYNC_STAGES), .TOUT_RST(TOUT_RST), .SYNC_RST(SYNC_RST),
        .TH_W(TH_W), .PPM_SHIFT(PPM_SHIFT), .SYNC_REG(SYNC_REG), .SYNC_POW(SYNC_POW), .RD16(RD16)
    ) u_rc (
        .clk(clk), .rst_n(rst_n),
        .psel(apb_psel_i[SLOT]), .penable(apb_penable_i), .pwrite(apb_pwrite_i),
        .paddr(apb_paddr_i), .pwdata(apb_pwdata_i), .pstrb(apb_pstrb_i),
        .prdata(prdata), .pready(pready), .pslverr(pslverr),
        .rc_in_i(rc_in_i), .tick_ms_i(tick_ms_i),
        .rc_valid_o(rc_valid_o), .rc_failsafe_o(rc_failsafe_o), .rc_frame_o(rc_frame_o),
        .rc_arm_o(rc_arm_o), .rc_thr_low_o(rc_thr_low_o), .rc_data_o(rc_data_o)
    );

    assign apb_pready_o  = {{(NUM_SLOTS-1){1'b0}}, pready}  << SLOT;
    assign apb_pslverr_o = {{(NUM_SLOTS-1){1'b0}}, pslverr} << SLOT;
    assign apb_prdata_o  = {{(NUM_SLOTS*32-32){1'b0}}, prdata} << (SLOT*32);

endmodule
