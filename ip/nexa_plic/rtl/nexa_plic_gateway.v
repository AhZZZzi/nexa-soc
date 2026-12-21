//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_plic_gateway.v
//  Module      : nexa_plic_gateway
//  Description : Interrupt gateway for one source: optional CDC synchroniser
//                (via nexa_cdc_sync), optional level/rising-edge detection
//                using parent-shared armed_i (saves FFs per source), and RISC-V
//                PLIC claim/complete hold-off gating.
//                Technology-neutral IEEE 1364-2001 Verilog.
//  Clock/Reset : clk / rst_n (async assert, active-low, sync release outside)
//  Version     : 1.2
//  Notes       : - SYNC_STAGES = 0: synchronous bypass (internal SoC sources).
//                  SYNC_STAGES >= 2: multi-stage synchroniser via nexa_cdc_sync.
//                - HAS_EDGE_MODE = 1: supports edge_mode_i (0=level, 1=rising)
//                  with a 2-FF gateway FSM.
//                - HAS_EDGE_MODE = 0: level-only with a single claimed_q FF
//                  (ip_o = src_sync & ~claimed_q), saving 2 FFs per source.
//                - armed_i is driven by a single shared counter in the parent,
//                  avoiding N redundant post-reset arming shift registers.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_plic_gateway #(
    parameter SYNC_STAGES   = 2,    // 0 = sync bypass, or >= 2
    parameter HAS_EDGE_MODE = 1     // 1 = level + edge, 0 = level only
) (
    input  wire clk,
    input  wire rst_n,

    input  wire irq_src_i,          // external/internal interrupt source
    input  wire armed_i,            // shared post-reset arming enable
    input  wire edge_mode_i,        // 0 = level-high, 1 = rising-edge
    input  wire claim_i,            // 1-cycle pulse: interrupt claimed
    input  wire complete_i,         // 1-cycle pulse: interrupt service complete

    output wire ip_o                // interrupt pending to PLIC core (registered)
);

    //--------------------------------------------------------------------------
    // Optional input synchroniser
    //--------------------------------------------------------------------------
    wire src_sync;

    generate
        if (SYNC_STAGES == 0) begin : g_nosync
            assign src_sync = irq_src_i;
        end else begin : g_sync
            nexa_cdc_sync #(.WIDTH(1), .STAGES(SYNC_STAGES)) u_sync (
                .clk   (clk),
                .rst_n (rst_n),
                .d_i   (irq_src_i),
                .q_o   (src_sync)
            );
        end
    endgenerate

    //--------------------------------------------------------------------------
    // Gateway FSM (HAS_EDGE_MODE=1: 2-FF FSM + prev_q; =0: 1-FF claimed_q)
    //--------------------------------------------------------------------------
    localparam [1:0] S_IDLE    = 2'd0,
                     S_PENDING = 2'd1,
                     S_CLAIMED = 2'd2;

    generate
        if (HAS_EDGE_MODE != 0) begin : g_edge
            reg prev_q;
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) prev_q <= 1'b0;
                else        prev_q <= src_sync;
            end
            wire rise          = armed_i & src_sync & ~prev_q;
            wire trigger_ev    = edge_mode_i ? rise : src_sync;
            wire drop_if_level = !edge_mode_i && !src_sync;

            reg [1:0] state_q;
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    state_q <= S_IDLE;
                end else begin
                    case (state_q)
                        S_IDLE: begin
                            if (trigger_ev)
                                state_q <= S_PENDING;
                        end
                        S_PENDING: begin
                            if (claim_i)
                                state_q <= S_CLAIMED;
                            else if (drop_if_level)
                                state_q <= S_IDLE;
                        end
                        S_CLAIMED: begin
                            if (complete_i)
                                state_q <= S_IDLE;
                        end
                        default: state_q <= S_IDLE;
                    endcase
                end
            end

            assign ip_o = (state_q == S_PENDING);
        end else begin : g_level_only
            /* verilator lint_off UNUSEDSIGNAL */
            wire _unused_edge = armed_i & edge_mode_i;
            /* verilator lint_on UNUSEDSIGNAL */

            reg claimed_q;
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n)          claimed_q <= 1'b0;
                else if (claim_i)    claimed_q <= 1'b1;
                else if (complete_i) claimed_q <= 1'b0;
            end

            assign ip_o = src_sync & ~claimed_q;
        end
    endgenerate

endmodule
