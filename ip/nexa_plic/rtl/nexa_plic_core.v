//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_plic_core.v
//  Module      : nexa_plic_core
//  Description : PLIC core with optimised O(log2(NUM_SRC)) binary tournament
//                tree priority arbiter (zero-encoded eligibility eliminates
//                separate valid bits/gates), optional mid-tree pipeline stage
//                (PIPE_ARB=1 for high-Fmax ASICs), and registered eip_o.
//                Technology-neutral IEEE 1364-2001 Verilog.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.2
//  Notes       : - Supports NUM_SRC = 1..63 usable sources (Source IDs 1..NUM_SRC;
//                  ID 0 = no interrupt).
//                - Tie-breaking: lower Source ID wins on equal priority.
//                - Zero-priority encoding: ineligible sources enter leaf with
//                  priority = 0, so (r_p > l_p) alone handles eligibility and
//                  tie-breaking at every tree node with minimal area & delay.
//                - PIPE_ARB = 1 inserts registers halfway down the tree
//                  (at level LEVELS/2), halving combinational critical path.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_plic_core #(
    parameter NUM_SRC  = 16,       // 1..63 usable interrupt sources (IDs 1..NUM_SRC)
    parameter NUM_TGT  = 1,        // 1..4 targets (harts/contexts)
    parameter PRIO_W   = 3,        // priority bits, 1..8 (0 = disabled)
    parameter PIPE_ARB = 0         // 0 = 1-cycle combo tree, 1 = mid-tree pipeline reg
) (
    input  wire                       clk,
    input  wire                       rst_n,

    // per-source (index s corresponds to Source ID s+1)
    input  wire [NUM_SRC-1:0]         ip_i,       // interrupt pending
    input  wire [NUM_SRC*PRIO_W-1:0]  prio_i,     // source priority
    output wire [NUM_SRC-1:0]         claim_o,    // 1-cycle claim pulse
    output wire [NUM_SRC-1:0]         complete_o, // 1-cycle complete pulse

    // per-target config
    input  wire [NUM_TGT*NUM_SRC-1:0] ie_i,       // interrupt enable mask
    input  wire [NUM_TGT*PRIO_W-1:0]  thresh_i,   // priority threshold

    // claim/complete handshake (claim_id_i is the SETUP-latched ID for atomicity)
    input  wire [NUM_TGT-1:0]         claim_rd_i,
    input  wire [NUM_TGT*8-1:0]       claim_id_i,
    input  wire [NUM_TGT-1:0]         compl_wr_i,
    input  wire [NUM_TGT*8-1:0]       compl_id_i,

    output wire [NUM_TGT*8-1:0]       claim_id_o, // current highest-priority ID
    output wire [NUM_TGT-1:0]         eip_o       // registered external IRQ pending
);

    localparam TREE_N = (NUM_SRC <= 2)  ? 2  :
                        (NUM_SRC <= 4)  ? 4  :
                        (NUM_SRC <= 8)  ? 8  :
                        (NUM_SRC <= 16) ? 16 :
                        (NUM_SRC <= 32) ? 32 : 64;

    localparam LEVELS = (TREE_N == 2)  ? 1 :
                        (TREE_N == 4)  ? 2 :
                        (TREE_N == 8)  ? 3 :
                        (TREE_N == 16) ? 4 :
                        (TREE_N == 32) ? 5 : 6;

    localparam PIPE_LV      = (LEVELS > 1) ? (LEVELS / 2) : 1;
    localparam NODES_STRIDE = TREE_N;

    //--------------------------------------------------------------------------
    // Per-target balanced binary tournament tree
    //--------------------------------------------------------------------------
    genvar gt, lv, n, k;
    generate
        for (gt = 0; gt < NUM_TGT; gt = gt + 1) begin : g_tgt
            wire [PRIO_W-1:0] tgt_thresh = thresh_i[gt*PRIO_W +: PRIO_W];

            /* verilator lint_off UNUSEDSIGNAL */
            wire [(LEVELS+1)*NODES_STRIDE*PRIO_W-1:0] t_prio;
            wire [(LEVELS+1)*NODES_STRIDE*8-1:0]      t_id;
            /* verilator lint_on UNUSEDSIGNAL */

            // Level 0: leaves (ineligible sources forced to prio=0, id=0)
            for (k = 0; k < TREE_N; k = k + 1) begin : g_leaf
                if (k < NUM_SRC) begin : g_src
                    wire [PRIO_W-1:0] s_prio = prio_i[k*PRIO_W +: PRIO_W];
                    wire              s_elig = ip_i[k] &&
                                               ie_i[gt*NUM_SRC + k] &&
                                               (s_prio > tgt_thresh);
                    localparam [7:0] SRC_ID = k + 1;
                    assign t_prio[k*PRIO_W +: PRIO_W] = s_elig ? s_prio : {PRIO_W{1'b0}};
                    assign t_id[k*8 +: 8]           = s_elig ? SRC_ID : 8'd0;
                end else begin : g_pad
                    assign t_prio[k*PRIO_W +: PRIO_W] = {PRIO_W{1'b0}};
                    assign t_id[k*8 +: 8]           = 8'd0;
                end
            end

            // Levels 1..LEVELS: tournament comparators (lowest ID wins ties)
            for (lv = 1; lv <= LEVELS; lv = lv + 1) begin : g_lv
                localparam integer PREV_OFF = (lv - 1) * NODES_STRIDE;
                localparam integer CUR_OFF  = lv * NODES_STRIDE;
                localparam integer N_CUR    = TREE_N >> lv;

                for (n = 0; n < N_CUR; n = n + 1) begin : g_node
                    wire [PRIO_W-1:0] l_p  = t_prio[(PREV_OFF + 2*n)*PRIO_W +: PRIO_W];
                    wire [PRIO_W-1:0] r_p  = t_prio[(PREV_OFF + 2*n + 1)*PRIO_W +: PRIO_W];
                    wire [7:0]        l_id = t_id[(PREV_OFF + 2*n)*8 +: 8];
                    wire [7:0]        r_id = t_id[(PREV_OFF + 2*n + 1)*8 +: 8];

                    wire              take_r = (r_p > l_p);
                    wire [PRIO_W-1:0] win_p  = take_r ? r_p  : l_p;
                    wire [7:0]        win_id = take_r ? r_id : l_id;

                    if (PIPE_ARB != 0 && lv == PIPE_LV) begin : g_pipe
                        reg [PRIO_W-1:0] p_q;
                        reg [7:0]        id_q;
                        always @(posedge clk or negedge rst_n) begin
                            if (!rst_n) begin
                                p_q  <= {PRIO_W{1'b0}};
                                id_q <= 8'd0;
                            end else begin
                                p_q  <= win_p;
                                id_q <= win_id;
                            end
                        end
                        assign t_prio[(CUR_OFF + n)*PRIO_W +: PRIO_W] = p_q;
                        assign t_id[(CUR_OFF + n)*8 +: 8]           = id_q;
                    end else begin : g_comb
                        assign t_prio[(CUR_OFF + n)*PRIO_W +: PRIO_W] = win_p;
                        assign t_id[(CUR_OFF + n)*8 +: 8]           = win_id;
                    end
                end

                // Tie off unused upper nodes in this level for lint cleanliness
                for (n = N_CUR; n < NODES_STRIDE; n = n + 1) begin : g_unused
                    assign t_prio[(CUR_OFF + n)*PRIO_W +: PRIO_W] = {PRIO_W{1'b0}};
                    assign t_id[(CUR_OFF + n)*8 +: 8]           = 8'd0;
                end
            end

            localparam integer ROOT_IDX = LEVELS * NODES_STRIDE;
            wire       has_irq_w = |t_prio[ROOT_IDX*PRIO_W +: PRIO_W];
            wire [7:0] best_id_w = has_irq_w ? t_id[ROOT_IDX*8 +: 8] : 8'd0;

            assign claim_id_o[gt*8 +: 8] = best_id_w;

            // Registered EIP output (glitch-free for ASIC timing closure)
            reg eip_q;
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) eip_q <= 1'b0;
                else        eip_q <= has_irq_w;
            end
            assign eip_o[gt] = eip_q;
        end
    endgenerate

    //--------------------------------------------------------------------------
    // Per-source claim & complete decoders
    //--------------------------------------------------------------------------
    genvar gs;
    generate
        for (gs = 0; gs < NUM_SRC; gs = gs + 1) begin : g_cc_dec
            localparam [7:0] MY_ID = gs + 1;
            reg clm_hit, cmp_hit;
            integer t;
            always @* begin
                clm_hit = 1'b0;
                cmp_hit = 1'b0;
                for (t = 0; t < NUM_TGT; t = t + 1) begin
                    if (claim_rd_i[t] && (claim_id_i[t*8 +: 8] == MY_ID))
                        clm_hit = 1'b1;
                    if (compl_wr_i[t] && (compl_id_i[t*8 +: 8] == MY_ID))
                        cmp_hit = 1'b1;
                end
            end
            assign claim_o[gs]    = clm_hit;
            assign complete_o[gs] = cmp_hit;
        end
    endgenerate

endmodule
