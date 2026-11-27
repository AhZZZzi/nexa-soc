//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_sync_fifo.v
//  Module      : nexa_sync_fifo
//  Description : Small synchronous FIFO, first-word-fall-through read side
//                (rd_data_o always shows the oldest word while rd_valid_o = 1).
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Parameters  : DATA_W payload width, ADDR_W depth = 2**ADDR_W words
//  Notes       : - Meant for a few words (register array, asynchronous read).
//                  For large depths use nexa_ram_sdp and a registered read.
//                - No full flag: the user guarantees there is room (the NPU
//                  controller reserves a slot before it produces a result).
//                  A push into a full FIFO is reported in simulation.
//                - Pointers and the word count are the only reset state.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_sync_fifo #(
    parameter DATA_W = 64,
    parameter ADDR_W = 3
) (
    input  wire                clk,
    input  wire                rst_n,

    input  wire                wr_en_i,
    input  wire [DATA_W-1:0]   wr_data_i,

    output wire                rd_valid_o,
    input  wire                rd_ready_i,
    output wire [DATA_W-1:0]   rd_data_o,

    output wire [ADDR_W:0]     count_o
);

    localparam DEPTH = 1 << ADDR_W;

    reg [DATA_W-1:0] mem [0:DEPTH-1];
    reg [ADDR_W-1:0] wptr_q, rptr_q;
    reg [ADDR_W:0]   count_q;

    wire push = wr_en_i;
    wire pop  = rd_ready_i & (count_q != {(ADDR_W+1){1'b0}});

    always @(posedge clk) begin
        if (push) mem[wptr_q] <= wr_data_i;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wptr_q  <= {ADDR_W{1'b0}};
            rptr_q  <= {ADDR_W{1'b0}};
            count_q <= {(ADDR_W+1){1'b0}};
        end else begin
            if (push) wptr_q <= wptr_q + {{(ADDR_W-1){1'b0}}, 1'b1};
            if (pop)  rptr_q <= rptr_q + {{(ADDR_W-1){1'b0}}, 1'b1};
            case ({push, pop})
                2'b10:   count_q <= count_q + {{ADDR_W{1'b0}}, 1'b1};
                2'b01:   count_q <= count_q - {{ADDR_W{1'b0}}, 1'b1};
                default: count_q <= count_q;
            endcase
        end
    end

    assign rd_valid_o = (count_q != {(ADDR_W+1){1'b0}});
    assign rd_data_o  = mem[rptr_q];
    assign count_o    = count_q;

    // synthesis translate_off
    always @(posedge clk) begin
        if (rst_n && push && (count_q == DEPTH) && !pop)
            $display("[%0t] nexa_sync_fifo: push into a full FIFO", $time);
    end
    // synthesis translate_on

endmodule
