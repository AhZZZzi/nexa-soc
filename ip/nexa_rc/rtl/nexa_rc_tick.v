//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_rc_tick.v
//  Module      : nexa_rc_tick
//  Description : Time base of the RC input: one registered pulse per microsecond
//                and one per millisecond. Both are down counters (decrement +
//                zero detect), no magnitude comparator.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Parameters  : US_DIV  clocks per microsecond (>= 1, = round(CLK_HZ / 1e6))
//                MS_EXT  1 = the 1 ms pulse comes from ms_i (for example the
//                        SoC timer tc_o), the internal 10-bit counter is removed
//  Notes       : - us_tick_o / ms_tick_o are flop outputs, one clock wide.
//                - ms_i must be a synchronous one-clock pulse.
//                - Flops: ceil(log2(US_DIV)) + 1  (+ 11 when MS_EXT = 0, else + 1).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_rc_tick #(
    parameter US_DIV = 50,
    parameter MS_EXT = 0
) (
    input  wire clk,
    input  wire rst_n,
    input  wire ms_i,
    output wire us_tick_o,
    output wire ms_tick_o
);

    function integer clog2;
        input integer v;
        integer n;
        begin
            clog2 = 0;
            for (n = 1; n < v; n = n * 2) clog2 = clog2 + 1;
        end
    endfunction

    localparam integer US_W      = (US_DIV > 1) ? clog2(US_DIV) : 1;
    localparam integer US_DIV_M1 = US_DIV - 1;
    localparam [US_W-1:0] US_LOAD = US_DIV_M1[US_W-1:0];
    localparam [US_W-1:0] US_ONE  = {{(US_W-1){1'b0}}, 1'b1};

    reg [US_W-1:0] usc_q;
    reg            us_q;
    wire           us_last = (usc_q == {US_W{1'b0}});

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            usc_q <= US_LOAD;
            us_q  <= 1'b0;
        end else begin
            us_q  <= us_last;
            usc_q <= us_last ? US_LOAD : (usc_q - US_ONE);
        end
    end

    assign us_tick_o = us_q;

    generate
        if (MS_EXT == 0) begin : g_ms_int
            localparam [9:0] MS_LOAD = 10'd999;
            wire _unused_ms_i = &{1'b0, ms_i};
            reg [9:0] msc_q;
            reg       ms_q;
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    msc_q <= MS_LOAD;
                    ms_q  <= 1'b0;
                end else begin
                    ms_q <= 1'b0;
                    if (us_q) begin
                        if (msc_q == 10'd0) begin
                            msc_q <= MS_LOAD;
                            ms_q  <= 1'b1;
                        end else begin
                            msc_q <= msc_q - 10'd1;
                        end
                    end
                end
            end
            assign ms_tick_o = ms_q;
        end else begin : g_ms_ext
            reg ms_q;
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) ms_q <= 1'b0;
                else        ms_q <= ms_i;
            end
            assign ms_tick_o = ms_q;
        end
    endgenerate

endmodule
