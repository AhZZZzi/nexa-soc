//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_loopsync_core.v
//  Module      : nexa_loopsync_core
//  Description : Deterministic control-loop synchronization and DRDY trigger
//                engine for UAV flight control.
//                Features:
//                  - Dual-FF synchronised external/internal DRDY edge detector
//                    with configurable polarity and glitch holdoff window.
//                  - Programmable down-counter period timer (internal rate
//                    mode or external DRDY with automatic timer failover).
//                  - Glitch-free registered loop_trig_o and 1:(SUB_DIV+1)
//                    sub_trig_o (for outer loops: Fusion / Position / Teleg).
//                  - Non-reset profiler counters (LAST_LAT, MAX_LAT, LOOP_CNT,
//                    OVR_CNT) to keep OpenLane reset tree lean.
//  Clock/Reset : clk / rst_n (async assert, active-low); single clock domain.
//  Version     : 1.0
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_loopsync_core #(
    parameter NUM_SRC     = 2,
    parameter CNT_W       = 20,
    parameter LAT_W       = 16,
    parameter HAS_PROF    = 1,
    parameter HAS_SUB_DIV = 1,
    parameter HAS_LOOP    = 1
) (
    input  wire               clk,
    input  wire               rst_n,

    // Control & config
    input  wire               en_i,
    input  wire [1:0]         mode_i,      // 0=INT_TIMER, 1=EXT_DRDY, 2=EXT+FAILOVER
    input  wire [1:0]         src_sel_i,
    input  wire               pol_i,       // 0=rising, 1=falling
    input  wire               loopback_i,
    input  wire               sw_trig_i,
    input  wire               clr_stats_i,
    input  wire [CNT_W-1:0]   period_i,
    input  wire [CNT_W-1:0]   tmo_i,
    input  wire [15:0]        holdoff_i,
    input  wire [7:0]         sub_div_i,

    // DRDY inputs (may be async external pins) & pipeline completion pulse
    input  wire [NUM_SRC-1:0] drdy_i,
    input  wire               done_i,

    // Registered trigger outputs & status
    output reg                loop_trig_o,
    output reg                sub_trig_o,
    output wire [NUM_SRC-1:0] drdy_sync_o,
    output wire               inflight_o,
    output wire               failover_o,

    // Event pulses (1-clock)
    output reg                trig_evt_o,
    output reg                done_evt_o,
    output reg                sub_evt_o,
    output reg                ovr_evt_o,
    output reg                tmo_evt_o,

    // Profiler readback
    output wire [31:0]        loop_cnt_o,
    output wire [LAT_W-1:0]   last_lat_o,
    output wire [LAT_W-1:0]   max_lat_o,
    output wire [15:0]        ovr_cnt_o
);

    localparam [1:0] M_INT      = 2'd0,
                     M_EXT      = 2'd1,
                     M_FAILOVER = 2'd2;

    wire loop_eff = (HAS_LOOP != 0) ? loopback_i : 1'b0;

    // -------------------------------------------------------------------------
    // 2-FF synchronisers + edge detect for DRDY sources
    // -------------------------------------------------------------------------
    reg [NUM_SRC-1:0] sync0_q, sync1_q, prev_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sync0_q <= {NUM_SRC{1'b0}};
            sync1_q <= {NUM_SRC{1'b0}};
            prev_q  <= {NUM_SRC{1'b0}};
        end else begin
            sync0_q <= drdy_i;
            sync1_q <= sync0_q;
            prev_q  <= sync1_q;
        end
    end

    assign drdy_sync_o = sync1_q;

    reg sel_cur, sel_prev;
    integer si;
    always @(*) begin
        sel_cur  = sync1_q[0];
        sel_prev = prev_q[0];
        for (si = 0; si < NUM_SRC; si = si + 1) begin
            if (src_sel_i == si[1:0]) begin
                sel_cur  = sync1_q[si];
                sel_prev = prev_q[si];
            end
        end
    end

    wire ext_edge = pol_i ? (sel_prev && !sel_cur) : (!sel_prev && sel_cur);

    // -------------------------------------------------------------------------
    // Trigger generation: shared down-counter for INT period / EXT timeout,
    // deglitch holdoff, and optional sub-divider.
    // -------------------------------------------------------------------------
    reg [CNT_W-1:0] cnt_q;
    reg [15:0]      hold_cnt_q;
    reg             failover_q;
    reg             lb_done_d1_q, lb_done_q;

    wire hold_busy   = (hold_cnt_q != 16'd0);
    wire ext_fire    = en_i && (mode_i == M_EXT || mode_i == M_FAILOVER) &&
                       ext_edge && !hold_busy;
    wire int_fire    = en_i && (mode_i == M_INT) && (cnt_q == {CNT_W{1'b0}});
    wire tmo_expired = en_i && (tmo_i != {CNT_W{1'b0}}) &&
                       (mode_i == M_EXT || mode_i == M_FAILOVER) &&
                       (cnt_q == {CNT_W{1'b0}});
    wire fail_fire   = (mode_i == M_FAILOVER) && tmo_expired;
    wire fire_w      = (en_i && sw_trig_i) || ext_fire || int_fire || fail_fire;

    wire done_eff_w  = en_i && (loop_eff ? lb_done_q : done_i);

    assign failover_o = failover_q;

    // Non-reset down-counters (synchronously loaded whenever !en_i)
    always @(posedge clk) begin
        if (!en_i) begin
            cnt_q      <= (mode_i == M_INT) ? period_i : tmo_i;
            hold_cnt_q <= 16'd0;
        end else begin
            // Holdoff down-counter
            if (ext_fire)
                hold_cnt_q <= holdoff_i;
            else if (hold_cnt_q != 16'd0)
                hold_cnt_q <= hold_cnt_q - 16'd1;

            // Shared period / timeout / failover down-counter
            if (mode_i == M_INT) begin
                if (cnt_q == {CNT_W{1'b0}})
                    cnt_q <= period_i;
                else
                    cnt_q <= cnt_q - {{(CNT_W-1){1'b0}}, 1'b1};
            end else if (ext_fire) begin
                cnt_q <= tmo_i;
            end else if (tmo_i != {CNT_W{1'b0}}) begin
                if (cnt_q == {CNT_W{1'b0}})
                    cnt_q <= (mode_i == M_FAILOVER && period_i != {CNT_W{1'b0}})
                           ? period_i : tmo_i;
                else
                    cnt_q <= cnt_q - {{(CNT_W-1){1'b0}}, 1'b1};
            end else begin
                cnt_q <= tmo_i;
            end
        end
    end

    // Optional sub-trigger divider (non-reset; loaded when !en_i)
    wire sub_fire_w;
    generate
        if (HAS_SUB_DIV != 0) begin : g_sub_div
            reg [7:0] sub_cnt_q;
            always @(posedge clk) begin
                if (!en_i) begin
                    sub_cnt_q <= 8'd0;
                end else if (fire_w) begin
                    if (sub_cnt_q == 8'd0)
                        sub_cnt_q <= sub_div_i;
                    else
                        sub_cnt_q <= sub_cnt_q - 8'd1;
                end
            end
            assign sub_fire_w = fire_w && (sub_cnt_q == 8'd0);
        end else begin : g_no_sub_div
            wire unused_sub_div_w = &{1'b0, sub_div_i};
            assign sub_fire_w = fire_w;
        end
    endgenerate

    // Control & registered glitch-free trigger outputs (async reset)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            failover_q   <= 1'b0;
            loop_trig_o  <= 1'b0;
            sub_trig_o   <= 1'b0;
            trig_evt_o   <= 1'b0;
            sub_evt_o    <= 1'b0;
            tmo_evt_o    <= 1'b0;
            lb_done_d1_q <= 1'b0;
            lb_done_q    <= 1'b0;
        end else begin
            loop_trig_o <= 1'b0;
            sub_trig_o  <= 1'b0;
            trig_evt_o  <= 1'b0;
            sub_evt_o   <= 1'b0;
            tmo_evt_o   <= 1'b0;

            lb_done_d1_q <= fire_w & loop_eff;
            lb_done_q    <= lb_done_d1_q;

            if (!en_i) begin
                failover_q <= 1'b0;
            end else begin
                if (ext_fire) begin
                    failover_q <= 1'b0;
                end else if (tmo_expired) begin
                    tmo_evt_o <= 1'b1;
                    if (mode_i == M_FAILOVER)
                        failover_q <= 1'b1;
                end

                if (fire_w) begin
                    loop_trig_o <= 1'b1;
                    trig_evt_o  <= 1'b1;
                end
                if (sub_fire_w) begin
                    sub_trig_o <= 1'b1;
                    sub_evt_o  <= 1'b1;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Pipeline latency & overrun monitor (stats registers without async reset)
    // -------------------------------------------------------------------------
    reg             inflight_q;
    reg [31:0]      loop_cnt_q;

    assign inflight_o = inflight_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            inflight_q <= 1'b0;
            done_evt_o <= 1'b0;
            ovr_evt_o  <= 1'b0;
        end else begin
            done_evt_o <= 1'b0;
            ovr_evt_o  <= 1'b0;

            if (!en_i || clr_stats_i) begin
                inflight_q <= 1'b0;
            end else begin
                if (fire_w) begin
                    inflight_q <= 1'b1;
                    if (inflight_q && !done_eff_w)
                        ovr_evt_o <= 1'b1;
                end else if (done_eff_w && inflight_q) begin
                    inflight_q <= 1'b0;
                end

                if (done_eff_w)
                    done_evt_o <= 1'b1;
            end
        end
    end

    // Non-reset profiler datapath (cleared synchronously via clr_stats_i)
    generate
        if (HAS_PROF != 0) begin : g_prof
            reg [LAT_W-1:0] lat_cnt_q, last_lat_q, max_lat_q;
            reg [15:0]      ovr_cnt_q;

            always @(posedge clk) begin
                if (clr_stats_i) begin
                    loop_cnt_q <= 32'd0;
                    lat_cnt_q  <= {LAT_W{1'b0}};
                    last_lat_q <= {LAT_W{1'b0}};
                    max_lat_q  <= {LAT_W{1'b0}};
                    ovr_cnt_q  <= 16'd0;
                end else if (en_i) begin
                    if (fire_w) begin
                        if (inflight_q && !done_eff_w && (ovr_cnt_q != 16'hFFFF))
                            ovr_cnt_q <= ovr_cnt_q + 16'd1;
                        lat_cnt_q <= {{(LAT_W-1){1'b0}}, 1'b1};
                    end else if (inflight_q && (lat_cnt_q != {LAT_W{1'b1}})) begin
                        lat_cnt_q <= lat_cnt_q + {{(LAT_W-1){1'b0}}, 1'b1};
                    end

                    if (done_eff_w) begin
                        loop_cnt_q <= loop_cnt_q + 32'd1;
                        if (inflight_q) begin
                            last_lat_q <= lat_cnt_q;
                            if (lat_cnt_q > max_lat_q)
                                max_lat_q <= lat_cnt_q;
                        end
                    end
                end
            end

            assign loop_cnt_o = loop_cnt_q;
            assign last_lat_o = last_lat_q;
            assign max_lat_o  = max_lat_q;
            assign ovr_cnt_o  = ovr_cnt_q;
        end else begin : g_no_prof
            always @(posedge clk) begin
                if (clr_stats_i)
                    loop_cnt_q <= 32'd0;
                else if (en_i && done_eff_w)
                    loop_cnt_q <= loop_cnt_q + 32'd1;
            end

            assign loop_cnt_o = loop_cnt_q;
            assign last_lat_o = {LAT_W{1'b0}};
            assign max_lat_o  = {LAT_W{1'b0}};
            assign ovr_cnt_o  = 16'd0;
        end
    endgenerate

endmodule
