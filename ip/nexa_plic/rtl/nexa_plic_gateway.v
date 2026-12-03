//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_plic_gateway.v
//  Module      : nexa_plic_gateway
//  Description : Interrupt gateway for one source: optional CDC synchroniser
//                (via nexa_cdc_sync), level or rising-edge trigger detection,
//                and RISC-V PLIC claim/complete hold-off gating.
//                Technology-neutral IEEE 1364-2001 Verilog.
//  Clock/Reset : clk / rst_n (async assert, active-low, sync release outside)
//  Version     : 1.1
//  Notes       : - SYNC_STAGES = 0: synchronous bypass (internal SoC sources).
//                  SYNC_STAGES >= 2: multi-stage synchroniser via nexa_cdc_sync.
//                - edge_mode_i = 0 (level): ip_o follows synchronised source
//                  until claimed; after claim, holds ip_o = 0 until complete_i.
//                - edge_mode_i = 1 (edge): rising edge sets pending; stays
//                  pending until claimed, then waits for complete_i.
//                - Post-reset arming guard suppresses false edges if irq_src_i
//                  is already high when reset releases.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_plic_gateway #(
    parameter SYNC_STAGES = 2       // 0 = sync bypass, or >= 2
) (
    input  wire clk,
    input  wire rst_n,

    input  wire irq_src_i,          // external/internal interrupt source
    input  wire edge_mode_i,        // 0 = level-high, 1 = rising-edge
    input  wire claim_i,            // 1-cycle pulse: interrupt claimed
    input  wire complete_i,         // 1-cycle pulse: interrupt service complete

    output wire ip_o                // interrupt pending to PLIC core (registered)
);

    localparam ARM_W = (SYNC_STAGES == 0) ? 1 : (SYNC_STAGES + 1);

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
    // Edge detector with post-reset arming guard
    //--------------------------------------------------------------------------
    reg              prev_q;
    reg [ARM_W-1:0]  arm_q;

    generate
        if (ARM_W == 1) begin : g_arm1
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    prev_q <= 1'b0;
                    arm_q  <= 1'b0;
                end else begin
                    prev_q <= src_sync;
                    arm_q  <= 1'b1;
                end
            end
        end else begin : g_armn
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    prev_q <= 1'b0;
                    arm_q  <= {ARM_W{1'b0}};
                end else begin
                    prev_q <= src_sync;
                    arm_q  <= {arm_q[ARM_W-2:0], 1'b1};
                end
            end
        end
    endgenerate

    wire armed = arm_q[ARM_W-1];
    wire rise  = armed & src_sync & ~prev_q;

    //--------------------------------------------------------------------------
    // Gateway FSM: IDLE -> PENDING -> CLAIMED -> IDLE
    //--------------------------------------------------------------------------
    localparam [1:0] S_IDLE    = 2'd0,
                     S_PENDING = 2'd1,
                     S_CLAIMED = 2'd2;

    reg [1:0] state_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_q <= S_IDLE;
        end else begin
            case (state_q)
                S_IDLE: begin
                    if (edge_mode_i ? rise : src_sync)
                        state_q <= S_PENDING;
                end
                S_PENDING: begin
                    if (claim_i)
                        state_q <= S_CLAIMED;
                    else if (!edge_mode_i && !src_sync)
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

endmodule
