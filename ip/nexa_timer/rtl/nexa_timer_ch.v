//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_timer_ch.v
//  Module      : nexa_timer_ch
//  Description : Single parameterisable timer channel: down-counting prescaler
//                (fast zero-detect), up-counter, compare match, one-shot and
//                continuous auto-reload modes.
//                Technology-neutral IEEE 1364-2001 Verilog: no vendor macros,
//                no RAM/ROM primitives, no latches, no gated clocks.
//  Clock/Reset : clk / rst_n (async assert, active-low, sync release outside)
//  Version     : 1.2
//  Notes       : - Prescaler counts down from prescaler_i to 0 (period =
//                  prescaler_i + 1 clocks). Zero-detection (~|psc_q) eliminates
//                  a full-width dynamic comparator for higher ASIC Fmax.
//                - Mode 0 (one-shot): counts up to compare_i, asserts tc_o for
//                  one clock cycle, then holds cnt_q at compare_i until load_i,
//                  mode_i=1, or compare_i is raised above cnt_q.
//                - Mode 1 (continuous): on match, reloads cnt_q from reload_i
//                  and pulses tc_o for one clock each period.
//                - tc_o is registered (glitch-free for ASIC timing closure);
//                  tc_hit_o is the pre-register match pulse for internal status.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_timer_ch #(
    parameter WIDTH = 32,          // counter / compare / reload width, 8..32
    parameter PSC_W = 16           // prescaler width, 1..32
) (
    input  wire             clk,
    input  wire             rst_n,

    // control
    input  wire             en_i,         // 1 = channel running
    input  wire             mode_i,       // 0 = one-shot, 1 = continuous
    input  wire [PSC_W-1:0] prescaler_i,  // tick period = prescaler_i + 1 clocks
    input  wire [WIDTH-1:0] compare_i,    // terminal count value
    input  wire [WIDTH-1:0] reload_i,     // reload value (continuous mode)
    input  wire             load_i,       // 1-cycle pulse: force load counter
    input  wire [WIDTH-1:0] load_val_i,   // value to load

    // status
    output wire [WIDTH-1:0] counter_o,    // current count
    output wire             tc_hit_o,     // pre-flop terminal count pulse
    output wire             tc_o          // terminal count pulse (1 clk, registered)
);

    localparam [PSC_W-1:0] PSC_ONE = {{(PSC_W-1){1'b0}}, 1'b1};
    localparam [WIDTH-1:0] CNT_ONE = {{(WIDTH-1){1'b0}}, 1'b1};

    //--------------------------------------------------------------------------
    // Down-counting prescaler (zero-detect avoids dynamic PSC_W comparator)
    //--------------------------------------------------------------------------
    reg [PSC_W-1:0] psc_q;
    wire            psc_zero = ~(|psc_q);
    wire            tick     = en_i & psc_zero;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            psc_q <= {PSC_W{1'b0}};
        else if (!en_i || load_i || psc_zero)
            psc_q <= prescaler_i;
        else
            psc_q <= psc_q - PSC_ONE;
    end

    //--------------------------------------------------------------------------
    // Counter & one-shot stop guard
    //--------------------------------------------------------------------------
    reg [WIDTH-1:0] cnt_q;
    reg             stopped_q;
    wire            match = (cnt_q == compare_i);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt_q     <= {WIDTH{1'b0}};
            stopped_q <= 1'b0;
        end else if (load_i) begin
            cnt_q     <= load_val_i;
            stopped_q <= 1'b0;
        end else if (mode_i) begin
            stopped_q <= 1'b0;
            if (en_i && tick)
                cnt_q <= match ? reload_i : (cnt_q + CNT_ONE);
        end else begin
            // One-shot mode: stay stopped while at compare_i until re-armed
            if (!match)
                stopped_q <= 1'b0;
            if (en_i && tick && !stopped_q) begin
                if (match)
                    stopped_q <= 1'b1;
                else
                    cnt_q <= cnt_q + CNT_ONE;
            end
        end
    end

    assign counter_o = cnt_q;

    //--------------------------------------------------------------------------
    // Terminal count pulse (pre-flop for internal status, registered for output)
    //--------------------------------------------------------------------------
    wire tc_hit = !load_i && en_i && tick && match && (mode_i || !stopped_q);
    reg  tc_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) tc_q <= 1'b0;
        else        tc_q <= tc_hit;
    end

    assign tc_hit_o = tc_hit;
    assign tc_o     = tc_q;

endmodule
