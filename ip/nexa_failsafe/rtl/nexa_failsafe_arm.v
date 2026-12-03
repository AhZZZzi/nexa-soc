//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_failsafe_arm.v
//  Module      : nexa_failsafe_arm
//  Description : Arm / disarm state machine with pre-arm checks, RC arm switch,
//                auto-disarm after landing and kill lock-out.
//                Technology-neutral IEEE 1364-2001 Verilog.
//  Clock/Reset : clk / rst_n (async assert, active-low). Reset state = DISARMED
//                with motor_en_o = 0 (outputs are safe out of reset).
//  Version     : 1.2
//  Notes       : State encoding (state_o): armed = state_o[0]
//                  2'b00 DISARMED   motors off
//                  2'b01 ARMED      motors may run
//                  2'b11 FAILSAFE   armed, a HOLD/LAND/KILL action is active
//                  2'b10 LOCKOUT    after kill: needs cmd_clear_i, no arming
//                - Arm is accepted only if: prearm_ok_i, no failsafe active, and
//                  (thr_req_i = 0 or thr_low_i = 1). Otherwise a reject pulse
//                  with the reason is generated.
//                - RC switch: rising edge = arm request, falling edge = disarm.
//                  rc_prev_q resets to 1, so a switch that is already ON at
//                  power-up does NOT arm; it must be cycled off, then on.
//                - Auto-disarm (HAS_AUTODIS = 1): while armed and thr_low_i stays 1
//                  for auto_tmo_i ticks (0 = disabled) -> DISARMED. Implemented
//                  as a down counter (no comparator); HAS_AUTODIS = 0 removes it.
//                - motor_en_o = armed AND NOT fs_kill_i, registered.
//                - All commands are 1-clk pulses. cmd_kill_i has priority.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_failsafe_arm #(
    parameter CNT_W       = 16,           // 4..31
    parameter HAS_AUTODIS = 1             // 0 removes the auto-disarm counter
) (
    input  wire             clk,
    input  wire             rst_n,

    input  wire             tick_i,

    // commands (1-clk pulses)
    input  wire             cmd_arm_i,
    input  wire             cmd_disarm_i,
    input  wire             cmd_kill_i,
    input  wire             cmd_clear_i,

    // RC arm switch
    input  wire             rc_arm_en_i,
    input  wire             rc_arm_i,

    // conditions
    input  wire             prearm_ok_i,  // all enabled pre-arm checks pass
    input  wire             thr_req_i,    // 1 = throttle must be low to arm
    input  wire             thr_low_i,
    input  wire             fs_active_i,  // any failsafe action active
    input  wire             fs_kill_i,    // KILL action active
    input  wire             kill_disarm_i,// 1 = KILL action -> LOCKOUT
    input  wire [CNT_W-1:0] auto_tmo_i,

    // outputs (registered)
    output wire [1:0]       state_o,
    output wire             armed_o,
    output wire             motor_en_o,
    output wire             chg_o,        // pulse: armed state changed
    output wire             rej_prearm_o, // pulse: arm rejected, pre-arm fail
    output wire             rej_fs_o,     // pulse: arm rejected, failsafe active
    output wire             rej_thr_o,    // pulse: arm rejected, throttle not low
    output wire             rej_lock_o    // pulse: arm rejected, lock-out
);

    localparam [CNT_W-1:0] ONE = {{(CNT_W-1){1'b0}}, 1'b1};

    localparam [1:0] ST_DISARMED = 2'b00,
                     ST_ARMED    = 2'b01,
                     ST_FS       = 2'b11,
                     ST_LOCKOUT  = 2'b10;

    reg [1:0] state_q, state_n;

    //--------------------------------------------------------------------------
    // RC switch edge detect (resets to 1: ON-at-boot never arms)
    //--------------------------------------------------------------------------
    reg rc_prev_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) rc_prev_q <= 1'b1;
        else        rc_prev_q <= rc_arm_i;
    end

    wire rc_rise = rc_arm_en_i &  rc_arm_i & ~rc_prev_q;
    wire rc_fall = rc_arm_en_i & ~rc_arm_i &  rc_prev_q;

    wire arm_req    = cmd_arm_i    | rc_rise;
    wire disarm_req = cmd_disarm_i | rc_fall;

    //--------------------------------------------------------------------------
    // Auto-disarm timer (down counter, optional)
    //--------------------------------------------------------------------------
    wire auto_dis;

    generate
        if (HAS_AUTODIS != 0) begin : g_ad
            reg  [CNT_W-1:0] ad_cnt_q;
            wire             ad_en = (|auto_tmo_i) & state_q[0];

            // no reset: loaded every clock while disarmed (state resets to DISARMED)
            always @(posedge clk) begin
                if (!ad_en || !thr_low_i)
                    ad_cnt_q <= auto_tmo_i;            // tracks the limit
                else if (tick_i && (|ad_cnt_q))
                    ad_cnt_q <= ad_cnt_q - ONE;
            end

            assign auto_dis = ad_en & thr_low_i & ~(|ad_cnt_q);
        end else begin : g_noad
            assign auto_dis = 1'b0;
        end
    endgenerate

    //--------------------------------------------------------------------------
    // Next state
    //--------------------------------------------------------------------------
    wire arm_ok = prearm_ok_i & ~fs_active_i & (~thr_req_i | thr_low_i);

    reg rej_prearm_n, rej_fs_n, rej_thr_n, rej_lock_n;

    always @* begin
        state_n      = state_q;
        rej_prearm_n = 1'b0;
        rej_fs_n     = 1'b0;
        rej_thr_n    = 1'b0;
        rej_lock_n   = 1'b0;

        if (cmd_kill_i) begin
            state_n = ST_LOCKOUT;
        end else begin
            case (state_q)
                ST_DISARMED: begin
                    if (arm_req) begin
                        if (arm_ok) begin
                            state_n = ST_ARMED;
                        end else begin
                            rej_prearm_n = ~prearm_ok_i;
                            rej_fs_n     = fs_active_i;
                            rej_thr_n    = thr_req_i & ~thr_low_i;
                        end
                    end
                end

                ST_ARMED: begin
                    if (disarm_req | auto_dis)       state_n = ST_DISARMED;
                    else if (fs_kill_i & kill_disarm_i) state_n = ST_LOCKOUT;
                    else if (fs_active_i)            state_n = ST_FS;
                end

                ST_FS: begin
                    if (disarm_req | auto_dis)       state_n = ST_DISARMED;
                    else if (fs_kill_i & kill_disarm_i) state_n = ST_LOCKOUT;
                    else if (!fs_active_i)           state_n = ST_ARMED;
                end

                default: begin                       // ST_LOCKOUT
                    if (cmd_clear_i)                 state_n = ST_DISARMED;
                    else if (arm_req)                rej_lock_n = 1'b1;
                end
            endcase
        end
    end

    //--------------------------------------------------------------------------
    // Registers (all outputs from flops)
    //--------------------------------------------------------------------------
    reg motor_en_q, chg_q;
    reg rej_prearm_q, rej_fs_q, rej_thr_q, rej_lock_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_q      <= ST_DISARMED;
            motor_en_q   <= 1'b0;
            chg_q        <= 1'b0;
            rej_prearm_q <= 1'b0;
            rej_fs_q     <= 1'b0;
            rej_thr_q    <= 1'b0;
            rej_lock_q   <= 1'b0;
        end else begin
            state_q      <= state_n;
            motor_en_q   <= state_n[0] & ~fs_kill_i;
            chg_q        <= (state_n[0] != state_q[0]);
            rej_prearm_q <= rej_prearm_n;
            rej_fs_q     <= rej_fs_n;
            rej_thr_q    <= rej_thr_n;
            rej_lock_q   <= rej_lock_n;
        end
    end

    assign state_o      = state_q;
    assign armed_o      = state_q[0];
    assign motor_en_o   = motor_en_q;
    assign chg_o        = chg_q;
    assign rej_prearm_o = rej_prearm_q;
    assign rej_fs_o     = rej_fs_q;
    assign rej_thr_o    = rej_thr_q;
    assign rej_lock_o   = rej_lock_q;

endmodule
