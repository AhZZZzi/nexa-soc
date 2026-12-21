//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_npu_mac_pe.v
//  Module      : nexa_npu_mac_pe
//  Description : Signed multiply-accumulate processing element of the NPU.
//                Computes a dot product: acc = sum(a_i * w_i) over a sequence
//                of valid input pairs, marked by first_i / last_i.
//  Clock/Reset : clk / rst_n (async assert, active-low). Only the control
//                registers are reset; the data registers are not.
//  Version     : 1.0
//  Pipeline    : 3 stages, one product per clock, fully registered:
//                  S0 input registers (a, w, control)
//                  S1 multiplier output register (2*DATA_W bits)
//                  S2 accumulator register (ACC_W bits)
//                Latency: a pair presented in cycle 0 is accumulated and
//                visible on acc_o in cycle 3; done_o is high in the same cycle
//                as the acc_o of a last_i pair. Throughput: 1 pair per clock.
//  Notes       : - first_i starts a new dot product: the accumulator is loaded
//                  with the product instead of adding to the old value, so no
//                  separate clear cycle is needed.
//                - first_i and last_i may be high together (1-element sum).
//                - Pairs with valid_i = 0 are ignored: the accumulator holds,
//                  so gaps inside a dot product are allowed.
//                - acc_o is only meaningful while done_o = 1 (it keeps running
//                  between results and is X in simulation before the first).
//                - No saturation here: ACC_W = 32 holds 2**15 products of two
//                  signed 8-bit values without overflow. Bias, requantisation,
//                  ReLU and saturation belong to the post-processing stage.
//                - The multiplier is plain "*" so FPGA tools map it to a DSP
//                  block and ASIC flows to a multiplier; keep S1 as a register
//                  so the multiplier sits alone between two register stages.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_npu_mac_pe #(
    parameter DATA_W = 8,
    parameter ACC_W  = 32
) (
    input  wire                      clk,
    input  wire                      rst_n,

    input  wire                      valid_i,    // a_i / w_i carry a pair
    input  wire                      first_i,    // first pair of a dot product
    input  wire                      last_i,     // last pair of a dot product
    input  wire signed [DATA_W-1:0]  a_i,        // activation
    input  wire signed [DATA_W-1:0]  w_i,        // weight

    output reg  signed [ACC_W-1:0]   acc_o,      // running / final sum
    output reg                       done_o      // acc_o holds a final sum
);

    localparam PROD_W = 2 * DATA_W;

    //--------------------------------------------------------------------------
    // S0: input registers
    //--------------------------------------------------------------------------
    reg                      v0_q, f0_q, l0_q;
    reg signed [DATA_W-1:0]  a_q, w_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v0_q <= 1'b0;
            f0_q <= 1'b0;
            l0_q <= 1'b0;
        end else begin
            v0_q <= valid_i;
            f0_q <= first_i;
            l0_q <= last_i;
        end
    end

    always @(posedge clk) begin
        a_q <= a_i;
        w_q <= w_i;
    end

    //--------------------------------------------------------------------------
    // S1: multiplier register
    //--------------------------------------------------------------------------
    reg                      v1_q, f1_q, l1_q;
    reg signed [PROD_W-1:0]  prod_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v1_q <= 1'b0;
            f1_q <= 1'b0;
            l1_q <= 1'b0;
        end else begin
            v1_q <= v0_q;
            f1_q <= f0_q;
            l1_q <= l0_q;
        end
    end

    always @(posedge clk) begin
        prod_q <= a_q * w_q;
    end

    //--------------------------------------------------------------------------
    // S2: accumulator
    //--------------------------------------------------------------------------
    wire signed [ACC_W-1:0] prod_ext = {{(ACC_W-PROD_W){prod_q[PROD_W-1]}}, prod_q}; // explicit sign extension

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) done_o <= 1'b0;
        else        done_o <= v1_q & l1_q;
    end

    always @(posedge clk) begin
        if (v1_q) acc_o <= f1_q ? prod_ext : (acc_o + prod_ext);
    end

endmodule
