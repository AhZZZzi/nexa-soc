//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_failsafe_macro.v
//  Module      : nexa_failsafe_macro
//  Description : Thin hardening wrapper for OpenLane / any ASIC flow. It fixes
//                the configuration of nexa_apb_failsafe through parameter
//                DEFAULTS, so a flow that cannot pass Verilog parameters (only
//                DESIGN_NAME, VERILOG_FILES, clock) still builds the exact
//                configuration you want. Edit the defaults below.
//                Port list is identical to nexa_apb_failsafe.
//  Version     : 1.2
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_failsafe_macro #(
    // ---- configuration of the hardened block (edit here) ----
    parameter NUM_HB       = 3,
    parameter NUM_FLT      = 4,
    parameter NUM_PREARM   = 4,
    parameter CNT_W        = 16,
    parameter HB_W         = 12,
    parameter DEB_W        = 5,
    parameter TICK_W       = 17,
    parameter TICK_EXT     = 1,      // 1: tick from the SoC timer (tc_o), no divider
    parameter HAS_WIN      = 0,
    parameter HAS_AUTODIS  = 0,
    parameter APB_LIGHT    = 0,      // 1 only if the SoC APB path has timing margin
    parameter IN_SYNC      = 0,
    parameter RST_HOLD     = 16
) (
    input  wire                  clk,
    input  wire                  rst_n,
    input  wire                  por_n,

    input  wire                  psel,
    input  wire                  penable,
    input  wire                  pwrite,
    input  wire [11:0]           paddr,
    input  wire [31:0]           pwdata,
    input  wire [3:0]            pstrb,
    output wire [31:0]           prdata,
    output wire                  pready,
    output wire                  pslverr,

    input  wire                  tick_i,
    output wire                  tick_o,

    input  wire [NUM_HB-1:0]     alive_i,
    input  wire [NUM_FLT-1:0]    flt_i,
    input  wire [NUM_PREARM-1:0] prearm_i,
    input  wire                  rc_arm_i,
    input  wire                  thr_low_i,
    input  wire                  wdt_halt_i,
    input  wire                  wdt_kick_i,

    output wire                  armed_o,
    output wire                  motor_en_o,
    output wire [1:0]            arm_state_o,
    output wire [1:0]            fs_action_o,
    output wire                  fs_active_o,
    output wire                  fs_kill_o,
    output wire                  wdt_rst_req_o,
    output wire                  irq_o
);

    nexa_apb_failsafe #(
        .NUM_HB(NUM_HB), .NUM_FLT(NUM_FLT), .NUM_PREARM(NUM_PREARM),
        .CNT_W(CNT_W), .HB_W(HB_W), .DEB_W(DEB_W), .TICK_W(TICK_W),
        .TICK_EXT(TICK_EXT), .HAS_WIN(HAS_WIN), .HAS_AUTODIS(HAS_AUTODIS),
        .APB_LIGHT(APB_LIGHT), .IN_SYNC(IN_SYNC), .RST_HOLD(RST_HOLD)
    ) u_failsafe (
        .clk(clk), .rst_n(rst_n), .por_n(por_n),
        .psel(psel), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata), .pready(pready), .pslverr(pslverr),
        .tick_i(tick_i), .tick_o(tick_o),
        .alive_i(alive_i), .flt_i(flt_i), .prearm_i(prearm_i),
        .rc_arm_i(rc_arm_i), .thr_low_i(thr_low_i),
        .wdt_halt_i(wdt_halt_i), .wdt_kick_i(wdt_kick_i),
        .armed_o(armed_o), .motor_en_o(motor_en_o), .arm_state_o(arm_state_o),
        .fs_action_o(fs_action_o), .fs_active_o(fs_active_o), .fs_kill_o(fs_kill_o),
        .wdt_rst_req_o(wdt_rst_req_o), .irq_o(irq_o)
    );

endmodule
