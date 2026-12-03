//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_failsafe_wdt.v
//  Module      : nexa_failsafe_wdt
//  Description : Two-stage, optionally windowed watchdog (down counter).
//                Technology-neutral IEEE 1364-2001 Verilog: no vendor macros,
//                no RAM primitives, no latches, no gated clocks.
//  Clock/Reset : clk / rst_n (async assert, active-low, sync release outside)
//  Version     : 1.2
//  Area        : one CNT_W down counter (decrement + zero detect, NO magnitude
//                comparator unless WINDOWED = 1), 2 stage flops, 3 pulse flops.
//  Notes       : - cnt_o = REMAINING ticks of the current stage.
//                - Stage 0 (run) : loaded with t1 on kick / enable, counts down.
//                                  Reaching 0 -> stage 1, pre_o pulses, loads t2.
//                - Stage 1 (warn): counts down. Reaching 0 -> stage 2, exp_o pulses.
//                - Stage 2 (exp) : holds. Only a valid kick (or en_i = 0) leaves it.
//                - A timeout value of 0 is treated as 1 (never "instant").
//                - New t1 / t2 values apply at the next load (kick / enable).
//                - While disabled, the counter keeps tracking t1, so the first
//                  period after enable is exactly t1 ticks.
//                - Window (WINDOWED = 1, win_en_i = 1): in stage 0 a kick is valid
//                  only while remaining <= win_i. A kick with remaining > win_i
//                  raises early_o and is ignored. Stage 1 / 2 kicks are always valid.
//                - halt_i freezes counting (debug halt). Kicks still work.
//                - en_q delays "run" by one clock so that an enable that is
//                  already 1 at reset release starts from a loaded counter.
//                - All event outputs are registered 1-clk pulses.
//                - cnt_q has no reset (smaller library flop); it is loaded while
//                  en_q = 0 (en_q resets to 0) before it can be used.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_failsafe_wdt #(
    parameter CNT_W    = 16,              // 4..31
    parameter WINDOWED = 1                // 0 removes the window comparator
) (
    input  wire             clk,
    input  wire             rst_n,

    input  wire             tick_i,       // time base pulse
    input  wire             en_i,         // 0 = counter reloaded, stage 0
    input  wire             halt_i,       // 1 = freeze counting
    input  wire             win_en_i,     // ignored when WINDOWED = 0
    input  wire             kick_i,       // 1-clk pulse (key already checked)
    input  wire [CNT_W-1:0] t1_i,
    input  wire [CNT_W-1:0] t2_i,
    input  wire [CNT_W-1:0] win_i,        // ignored when WINDOWED = 0

    output wire [CNT_W-1:0] cnt_o,        // remaining ticks
    output wire [1:0]       stage_o,      // 0 run, 1 warn, 2 expired
    output wire             pre_o,        // pulse: stage 0 -> 1
    output wire             exp_o,        // pulse: stage 1 -> 2
    output wire             early_o       // pulse: kick inside closed window
);

    localparam [CNT_W-1:0] ONE = {{(CNT_W-1){1'b0}}, 1'b1};

    localparam [1:0] S_RUN  = 2'd0,
                     S_WARN = 2'd1,
                     S_EXP  = 2'd2;

    // timeout 0 -> 1 : only bit 0 changes, one NOR tree per register
    wire [CNT_W-1:0] t1_e = {t1_i[CNT_W-1:1], t1_i[0] | ~(|t1_i)};
    wire [CNT_W-1:0] t2_e = {t2_i[CNT_W-1:1], t2_i[0] | ~(|t2_i)};

    reg [CNT_W-1:0] cnt_q;
    reg [1:0]       stage_q;
    reg             en_q;
    reg             pre_q, exp_q, early_q;

    wire cnt_z   = ~(|cnt_q);
    wire in_run  = (stage_q == S_RUN);

    wire win_closed;
    generate
        if (WINDOWED != 0) begin : g_win
            assign win_closed = in_run & win_en_i & (cnt_q > win_i);
        end else begin : g_nowin
            assign win_closed = 1'b0;
        end
    endgenerate

    wire kick_early = en_q & kick_i &  win_closed;
    wire kick_ok    = en_q & kick_i & ~win_closed;

    // control state: async reset
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            stage_q <= S_RUN;
            en_q    <= 1'b0;
            pre_q   <= 1'b0;
            exp_q   <= 1'b0;
            early_q <= 1'b0;
        end else begin
            en_q    <= en_i;
            pre_q   <= 1'b0;
            exp_q   <= 1'b0;
            early_q <= kick_early;

            if (!en_q || !en_i) begin             // disabled
                stage_q <= S_RUN;
                early_q <= 1'b0;
            end else if (kick_ok) begin
                stage_q <= S_RUN;
            end else if (!halt_i) begin
                case (stage_q)
                    S_RUN:  if (cnt_z) begin stage_q <= S_WARN; pre_q <= 1'b1; end
                    S_WARN: if (cnt_z) begin stage_q <= S_EXP;  exp_q <= 1'b1; end
                    default: ;                    // S_EXP: hold until kick / disable
                endcase
            end
        end
    end

    // datapath counter: NO reset (smaller flop, lighter reset tree). It is loaded
    // with t1 on every clock while en_q = 0, and en_q resets to 0, so it holds a
    // defined value before anything reads it.
    always @(posedge clk) begin
        if (!en_q || !en_i)      cnt_q <= t1_e;           // disabled: track t1
        else if (kick_ok)        cnt_q <= t1_e;
        else if (!halt_i) begin
            if (cnt_z) begin
                if (in_run) cnt_q <= t2_e;                // stage 0 -> 1: load t2
            end else if (tick_i) begin
                cnt_q <= cnt_q - ONE;
            end
        end
    end

    assign cnt_o   = cnt_q;
    assign stage_o = stage_q;
    assign pre_o   = pre_q;
    assign exp_o   = exp_q;
    assign early_o = early_q;

endmodule
