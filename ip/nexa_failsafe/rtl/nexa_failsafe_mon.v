//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_failsafe_mon.v
//  Module      : nexa_failsafe_mon
//  Description : Trigger monitors for the failsafe block (down counters).
//                NUM_HB  heartbeat sources: trigger when no alive_i pulse was
//                        seen for hb_tmo ticks (RC frame, MAVLink, GPS, ...).
//                NUM_FLT level fault inputs: trigger when flt_i stays high for
//                        flt_deb ticks (battery low, IMU fail, geofence, ...).
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.2
//  Area        : per source one down counter (decrement + zero detect, no
//                magnitude comparator) + 1 trigger flop. Heartbeat counters are
//                HB_W wide, fault counters DEB_W wide (both independent of the
//                watchdog width).
//  Notes       : - trig_o[NUM_HB-1:0] = heartbeat sources,
//                  trig_o[NUM_HB+NUM_FLT-1:NUM_HB] = fault inputs.
//                - trig_o is a registered LIVE level (latching is in the parent).
//                - A counter is reloaded with its limit on alive / while the
//                  input is inactive / while disabled, so a new limit applies at
//                  the next reload. Timeout 0 is treated as 1; debounce 0 means
//                  "trigger one clock after the input rises".
//                - alive_i must be a synchronous pulse (>= 1 clk). For a source
//                  in another clock domain, convert a toggle into a pulse in
//                  the source domain, do not pass raw async pulses.
//                - Counters have no reset (smaller library flop): they are loaded
//                  every clock while en_q = 0 and en_q resets to 0. Only the
//                  trigger flops are reset.
//                - en_q delays "run" by one clock after enable / reset release so
//                  the counters are loaded before they can fire.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_failsafe_mon #(
    parameter NUM_HB  = 3,                // 1..16
    parameter NUM_FLT = 4,                // 1..14
    parameter HB_W    = 12,               // 4..31, heartbeat counter width
    parameter DEB_W   = 5                 // 2..31, debounce counter width
) (
    input  wire                      clk,
    input  wire                      rst_n,

    input  wire                      tick_i,
    input  wire                      en_i,

    input  wire [NUM_HB-1:0]         alive_i,
    input  wire [NUM_HB*HB_W-1:0]    hb_tmo_i,
    input  wire [NUM_FLT-1:0]        flt_i,
    input  wire [DEB_W-1:0]          flt_deb_i,

    output wire [NUM_HB+NUM_FLT-1:0] trig_o
);

    localparam [HB_W-1:0]  ONE_H = {{(HB_W-1){1'b0}},  1'b1};
    localparam [DEB_W-1:0] ONE_D = {{(DEB_W-1){1'b0}}, 1'b1};

    reg en_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) en_q <= 1'b0;
        else        en_q <= en_i;
    end

    genvar g;
    generate
        //----------------------------------------------------------------------
        // Heartbeat watchdogs
        //----------------------------------------------------------------------
        for (g = 0; g < NUM_HB; g = g + 1) begin : g_hb
            wire [HB_W-1:0] tmo   = hb_tmo_i[g*HB_W +: HB_W];
            wire [HB_W-1:0] tmo_e = {tmo[HB_W-1:1], tmo[0] | ~(|tmo)};

            reg [HB_W-1:0] cnt_q;                 // no reset: loaded while !en_q
            reg            trig_q;
            wire           ld   = !en_q || !en_i || alive_i[g];
            wire           cz   = ~(|cnt_q);

            always @(posedge clk or negedge rst_n) begin
                if (!rst_n)   trig_q <= 1'b0;
                else if (ld)  trig_q <= 1'b0;
                else if (cz)  trig_q <= 1'b1;
            end

            always @(posedge clk) begin
                if (ld)                cnt_q <= tmo_e;
                else if (!cz && tick_i) cnt_q <= cnt_q - ONE_H;
            end

            assign trig_o[g] = trig_q;
        end

        //----------------------------------------------------------------------
        // Debounced fault inputs
        //----------------------------------------------------------------------
        for (g = 0; g < NUM_FLT; g = g + 1) begin : g_flt
            reg [DEB_W-1:0] cnt_q;                // no reset: loaded while !en_q
            reg             trig_q;
            wire            ld   = !en_q || !en_i || !flt_i[g];
            wire            cz   = ~(|cnt_q);

            always @(posedge clk or negedge rst_n) begin
                if (!rst_n)   trig_q <= 1'b0;
                else if (ld)  trig_q <= 1'b0;
                else if (cz)  trig_q <= 1'b1;
            end

            always @(posedge clk) begin
                if (ld)                 cnt_q <= flt_deb_i;
                else if (!cz && tick_i) cnt_q <= cnt_q - ONE_D;
            end

            assign trig_o[NUM_HB + g] = trig_q;
        end
    endgenerate

endmodule
