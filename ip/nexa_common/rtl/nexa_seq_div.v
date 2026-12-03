//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_seq_div.v
//  Module      : nexa_seq_div
//  Description : Unsigned sequential (restoring) divider. quo = num / den in
//                N_W + 1 clock cycles, one subtractor, no long combinational
//                path.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Notes       : - start_i is ignored while busy_o = 1.
//                - quo_o is valid while done_o = 1 (a 1-cycle pulse) and stays
//                  stable until the next start.
//                - den_i must not be 0 (the result would be all ones).
//                - Used for one-time configuration arithmetic (for example the
//                  reciprocal of a box-filter size), where speed is irrelevant.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_seq_div #(
    parameter N_W = 17,
    parameter D_W = 9
) (
    input  wire                 clk,
    input  wire                 rst_n,

    input  wire                 start_i,
    input  wire [N_W-1:0]       num_i,
    input  wire [D_W-1:0]       den_i,

    output wire                 busy_o,
    output wire                 done_o,
    output wire [N_W-1:0]       quo_o
);

    localparam CNT_W = $clog2(N_W + 1);

    reg                 busy_q, done_q;
    reg [CNT_W-1:0]     cnt_q;
    reg [N_W-1:0]       num_q, quo_q;
    reg [D_W-1:0]       den_q, rem_q;

    wire [D_W:0] trial = {rem_q, num_q[N_W-1]};          // 2 * rem + next numerator bit
    wire         ge    = (trial >= {1'b0, den_q});

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy_q <= 1'b0;
            done_q <= 1'b0;
            cnt_q  <= {CNT_W{1'b0}};
        end else begin
            done_q <= 1'b0;
            if (start_i && !busy_q) begin
                busy_q <= 1'b1;
                cnt_q  <= N_W;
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
            num_q <= num_i;
            den_q <= den_i;
            rem_q <= {D_W{1'b0}};
            quo_q <= {N_W{1'b0}};
        end else if (busy_q) begin
            num_q <= num_q << 1;
            quo_q <= {quo_q[N_W-2:0], ge};
            rem_q <= ge ? (trial[D_W-1:0] - den_q) : trial[D_W-1:0];
        end
    end

    assign busy_o = busy_q;
    assign done_o = done_q;
    assign quo_o  = quo_q;

endmodule
