//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_adc_avg.v
//  Module      : nexa_adc_avg
//  Description : Oversampling post-processor. Accumulates the N = 2^ovs_i raw
//                conversions of a channel (flagged by first_i / last_i from
//                nexa_adc_seq) and delivers their average: sum >> ovs_i.
//                Only instantiated when OVS_MAX > 0.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.4
//  Notes       : - One accumulator (RES+OVS_MAX bits) for ALL channels: the
//                  sequencer converts one channel N times in a row.
//                - Two register stages, no long path: [adder] -> acc_q, then
//                  [shifter] -> odat_q.
//                - The result is the truncated average, RES bits wide (the
//                  sum of N codes shifted right by n always fits).
//                - eos_i is delayed by the same pipeline depth so EOS never
//                  appears before the last result; busy_o is high while
//                  anything is still in flight (use it in BUSY).
//                - ovs_i must not change while a sweep is running.
//                - Latency after the last raw conversion: results valid 2
//                  clk later, eos_o 3 clk later.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_adc_avg #(
    parameter RES     = 12,
    parameter CH_W    = 3,
    parameter OVS_MAX = 3              // 1..7
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire [2:0]        ovs_i,    // log2(N), <= OVS_MAX

    // raw conversions from the sequencer
    input  wire              vld_i,
    input  wire              first_i,
    input  wire              last_i,
    input  wire [CH_W-1:0]   ch_i,
    input  wire [RES-1:0]    data_i,
    input  wire              eos_i,

    // averaged results
    output wire              vld_o,
    output wire [CH_W-1:0]   ch_o,
    output wire [RES-1:0]    data_o,
    output wire              eos_o,
    output wire              busy_o
);

    localparam AW = RES + OVS_MAX;

    reg [AW-1:0]   acc_q;
    reg            fin_q;
    reg [CH_W-1:0] ch_q;

    reg            vld_q;
    reg [CH_W-1:0] och_q;
    reg [RES-1:0]  odat_q;
    reg            e1_q, e2_q;

    wire [AW-1:0] base = first_i ? {AW{1'b0}} : acc_q;
    wire [AW-1:0] sum  = base + {{OVS_MAX{1'b0}}, data_i};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            acc_q  <= {AW{1'b0}};
            fin_q  <= 1'b0;
            ch_q   <= {CH_W{1'b0}};
            vld_q  <= 1'b0;
            och_q  <= {CH_W{1'b0}};
            odat_q <= {RES{1'b0}};
            e1_q   <= 1'b0;
            e2_q   <= 1'b0;
        end else begin
            fin_q <= 1'b0;
            vld_q <= 1'b0;
            e1_q  <= eos_i;
            e2_q  <= e1_q;

            // stage 1: accumulate
            if (vld_i) begin
                acc_q <= sum;
                if (last_i) begin
                    fin_q <= 1'b1;
                    ch_q  <= ch_i;
                end
            end

            // stage 2: divide by N (shift) and hand over
            if (fin_q) begin
                vld_q  <= 1'b1;
                och_q  <= ch_q;
                odat_q <= acc_q >> ovs_i;
            end
        end
    end

    assign vld_o  = vld_q;
    assign ch_o   = och_q;
    assign data_o = odat_q;
    assign eos_o  = e2_q;
    assign busy_o = fin_q | vld_q | e1_q | e2_q;

endmodule
