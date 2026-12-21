//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_rc_ppm.v
//  Module      : nexa_rc_ppm
//  Description : PPM-sum decoder. The channel value is the time (in us) between
//                two rising edges of the synchronised line, measured by the
//                shared interval timer of the parent. A gap longer than the sync
//                threshold marks the start of a frame.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Interface   : line_i   synchronous line, the RISING edge is the boundary
//                         (the parent chooses the pin polarity with INV)
//                long_i   registered flag: interval timer >= sync threshold
//                ok_i     registered flag: interval timer >= 200 us (glitch filter)
//                tmr_clr_o  combinational: this edge is accepted, restart the timer
//                we_o / idx_o  combinational: store the CURRENT timer value as
//                         channel idx_o (the timer is cleared at the end of the
//                         same clock, so the old value is what gets stored)
//                commit_o frame complete (>= NCH channels between two sync gaps)
//                err_o    frame had fewer than NCH channels
//  Notes       : - Edges closer than 200 us are ignored and do not restart the
//                  timer.
//                - Nothing is stored before the first sync gap after enable
//                  (lock_q), so a frame that started before EN is never mixed
//                  with a later one.
//                - Extra channels beyond NCH are ignored (the count saturates
//                  at NCH).
//                - Flops: 1 + 1 + 5 + 2 = 9.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_rc_ppm #(
    parameter NCH = 8                        // 1 .. 16
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       en_i,
    input  wire       line_i,
    input  wire       long_i,
    input  wire       ok_i,

    output wire       tmr_clr_o,
    output wire       we_o,
    output wire [4:0] idx_o,
    output wire       commit_o,
    output wire       err_o
);

    reg       line_d_q, lock_q;
    reg [4:0] pidx_q;
    reg       commit_q, err_q;

    wire edge_a = en_i & line_i & ~line_d_q & ok_i;
    wire full   = (pidx_q == NCH[4:0]);

    assign tmr_clr_o = edge_a;
    assign we_o      = edge_a & ~long_i & lock_q & ~full;
    assign idx_o     = pidx_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            line_d_q <= 1'b0;
            lock_q   <= 1'b0;
            pidx_q   <= 5'd0;
            commit_q <= 1'b0;
            err_q    <= 1'b0;
        end else begin
            line_d_q <= line_i;
            commit_q <= 1'b0;
            err_q    <= 1'b0;
            if (!en_i) begin
                lock_q <= 1'b0;
                pidx_q <= 5'd0;
            end else if (edge_a) begin
                if (long_i) begin                           // sync gap ended: a frame starts
                    if (lock_q) begin
                        if (full) commit_q <= 1'b1;
                        else      err_q    <= 1'b1;
                    end
                    lock_q <= 1'b1;
                    pidx_q <= 5'd0;
                end else if (lock_q && !full) begin
                    pidx_q <= pidx_q + 5'd1;
                end
            end
        end
    end

    assign commit_o = commit_q;
    assign err_o    = err_q;

endmodule
