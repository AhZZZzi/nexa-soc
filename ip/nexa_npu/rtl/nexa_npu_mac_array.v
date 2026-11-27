//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_npu_mac_array.v
//  Module      : nexa_npu_mac_array
//  Description : LANES processing elements side by side. One activation is
//                broadcast to every lane, each lane has its own weight, so one
//                input window produces LANES output channels at the same time.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Pipeline    : same as nexa_npu_mac_pe (3 clocks from the pair to acc_o).
//  Notes       : - Lane l uses w_i[8*l +: 8] and drives acc_o[32*l +: 32].
//                - All lanes run in lock step, so one done_o (lane 0) serves
//                  the whole array.
//                - Regular structure: the lanes are identical and only share
//                  the control wires and the activation, which keeps placement
//                  simple (a row of PEs).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_npu_mac_array #(
    parameter LANES  = 8,
    parameter DATA_W = 8,
    parameter ACC_W  = 32
) (
    input  wire                      clk,
    input  wire                      rst_n,

    input  wire                      valid_i,
    input  wire                      first_i,
    input  wire                      last_i,
    input  wire [DATA_W-1:0]         a_i,          // shared activation
    input  wire [LANES*DATA_W-1:0]   w_i,          // one weight per lane

    output wire [LANES*ACC_W-1:0]    acc_o,        // one sum per lane
    output wire                      done_o
);

    wire [LANES-1:0] done_v;

    genvar l;
    generate
        for (l = 0; l < LANES; l = l + 1) begin : g_lane
            nexa_npu_mac_pe #(.DATA_W(DATA_W), .ACC_W(ACC_W)) u_pe (
                .clk(clk), .rst_n(rst_n),
                .valid_i(valid_i), .first_i(first_i), .last_i(last_i),
                .a_i(a_i), .w_i(w_i[l*DATA_W +: DATA_W]),
                .acc_o(acc_o[l*ACC_W +: ACC_W]), .done_o(done_v[l])
            );
        end
    endgenerate

    assign done_o = done_v[0];

endmodule
