//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_seq_mul.v
//  Module      : nexa_seq_mul
//  Description : Unsigned sequential (shift-and-add) multiplier. One result in
//                B_W + 1 clock cycles, one adder, no large combinational path.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Notes       : - start_i is ignored while busy_o = 1.
//                - p_o is valid while done_o = 1 (a 1-cycle pulse) and stays
//                  stable until the next start.
//                - Used for the one-time layer geometry products of the NPU
//                  controller, where a combinational multiplier would only cost
//                  area and timing for no speed benefit.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_seq_mul #(
    parameter A_W = 16,
    parameter B_W = 16
) (
    input  wire                 clk,
    input  wire                 rst_n,

    input  wire                 start_i,
    input  wire [A_W-1:0]       a_i,
    input  wire [B_W-1:0]       b_i,

    output wire                 busy_o,
    output wire                 done_o,
    output wire [A_W+B_W-1:0]   p_o
);

    localparam P_W   = A_W + B_W;
    localparam CNT_W = $clog2(B_W + 1);

    reg                 busy_q, done_q;
    reg [P_W-1:0]       acc_q;
    reg [P_W-1:0]       mcand_q;
    reg [B_W-1:0]       mplier_q;
    reg [CNT_W-1:0]     cnt_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy_q <= 1'b0;
            done_q <= 1'b0;
            cnt_q  <= {CNT_W{1'b0}};
        end else begin
            done_q <= 1'b0;
            if (start_i && !busy_q) begin
                busy_q <= 1'b1;
                cnt_q  <= B_W;
            end else if (busy_q) begin
                cnt_q <= cnt_q - {{(CNT_W-1){1'b0}}, 1'b1};
                if (cnt_q == {{(CNT_W-1){1'b0}}, 1'b1}) begin
                    busy_q <= 1'b0;
                    done_q <= 1'b1;
                end
            end
        end
    end

    always @(posedge clk) begin
        if (start_i && !busy_q) begin
            acc_q    <= {P_W{1'b0}};
            mcand_q  <= {{B_W{1'b0}}, a_i};
            mplier_q <= b_i;
        end else if (busy_q) begin
            if (mplier_q[0]) acc_q <= acc_q + mcand_q;
            mcand_q  <= mcand_q << 1;
            mplier_q <= mplier_q >> 1;
        end
    end

    assign busy_o = busy_q;
    assign done_o = done_q;
    assign p_o    = acc_q;

endmodule
