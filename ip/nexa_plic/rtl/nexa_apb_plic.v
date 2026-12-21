//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_apb_plic.v
//  Module      : nexa_apb_plic
//  Description : APB-mapped Platform-Level Interrupt Controller (PLIC).
//                APB slot 2, base 0x4000_2000.  Technology-neutral IEEE 1364-2001
//                Verilog: shared post-reset arming (minimal gateway FFs),
//                optimised O(log2 N) tournament tree arbiter with optional
//                PIPE_ARB pipelining, optional HAS_EDGE_MODE, atomic SETUP-
//                latched claim handshake, and registered outputs for OpenLane /
//                ASIC physical design.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.2
//  Notes       : Register map (4 KB window, word-aligned, byte strobes honoured):
//
//                --- Source priority (0x000 .. 0x0FC) ---
//                0x000           PRIORITY[0]    RO   always 0 (reserved ID 0)
//                0x004 + (s-1)*4 PRIORITY[s]    RW   [PRIO_W-1:0], s=1..NUM_SRC
//                                                    (0 = disabled)
//
//                --- Interrupt pending (0x100 .. 0x104) ---
//                0x100           IP[31:0]       RO   bit s = Source ID s pending
//                0x104           IP[63:32]      RO   present if NUM_SRC >= 32
//
//                --- Trigger mode (0x180 .. 0x184) ---
//                0x180           TRIG_TYPE[31:0]  RW  bit s: 0=level, 1=rising edge
//                0x184           TRIG_TYPE[63:32] RW  present if NUM_SRC >= 32
//                                                    (RO 0 if HAS_EDGE_MODE=0)
//
//                --- Per-target enable (0x200 + tgt*0x80) ---
//                0x200+t*0x80    IE[t][31:0]    RW   bit s = Source ID s enabled
//                0x204+t*0x80    IE[t][63:32]   RW   present if NUM_SRC >= 32
//
//                --- Per-target threshold & claim/complete (0x800 + tgt*0x08) ---
//                0x800+t*0x08    THRESHOLD[t]   RW   [PRIO_W-1:0]
//                0x804+t*0x08    CLAIM_COMPL[t] R/W  read = claim ID (0 if none)
//                                                    write = complete Source ID
//
//                --- Capability (0xFF8 .. 0xFFC) ---
//                0xFF8           CAP2           RO   [0] HAS_EDGE_MODE, [1] PIPE_ARB
//                0xFFC           CAP            RO   [7:0]   NUM_SRC
//                                                    [11:8]  NUM_TGT
//                                                    [15:12] PRIO_W
//                                                    [31:16] 0x504C ("PL")
//
//                irq_src_i[k] maps to Source ID (k+1) for k = 0..NUM_SRC-1.
//                Write to RO or access to unmapped/unaligned offset -> PSLVERR.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_apb_plic #(
    parameter NUM_SRC       = 16,     // 1..63 usable sources (Source IDs 1..NUM_SRC)
    parameter NUM_TGT       = 1,      // 1..4  targets
    parameter PRIO_W        = 3,      // priority bits (1..8), levels = 2^PRIO_W - 1
    parameter SYNC_STAGES   = 2,      // 0 = sync bypass, or >= 2 CDC stages
    parameter HAS_EDGE_MODE = 1,      // 1 = RW TRIG_TYPE + edge detect, 0 = level only
    parameter PIPE_ARB      = 0       // 1 = mid-tree pipeline register for higher Fmax
) (
    input  wire                  clk,
    input  wire                  rst_n,

    // APB slave
    input  wire                  psel,
    input  wire                  penable,
    input  wire                  pwrite,
    input  wire [11:0]           paddr,
    input  wire [31:0]           pwdata,
    input  wire [3:0]            pstrb,
    output wire [31:0]           prdata,
    output wire                  pready,
    output wire                  pslverr,

    // interrupt sources (irq_src_i[k] = Source ID k+1)
    input  wire [NUM_SRC-1:0]    irq_src_i,

    // per-target external interrupt pending -> CPU(s) (registered)
    output wire [NUM_TGT-1:0]    eip_o
);

`ifndef SYNTHESIS
    initial begin
        if (NUM_SRC < 1 || NUM_SRC > 63) $display("nexa_apb_plic: NUM_SRC must be 1..63");
        if (NUM_TGT < 1 || NUM_TGT > 4)  $display("nexa_apb_plic: NUM_TGT must be 1..4");
        if (PRIO_W  < 1 || PRIO_W  > 8)  $display("nexa_apb_plic: PRIO_W must be 1..8");
        if (SYNC_STAGES != 0 && SYNC_STAGES < 2)
            $display("nexa_apb_plic: SYNC_STAGES must be 0 or >= 2");
    end
`endif

    //--------------------------------------------------------------------------
    // APB front-end (zero wait-state, registered PRDATA/PSLVERR)
    //--------------------------------------------------------------------------
    wire        reg_wr, reg_rd, reg_pwrite;
    wire [11:0] reg_addr;
    wire [31:0] reg_wdata;
    wire [3:0]  reg_wstrb;
    reg  [31:0] reg_rdata;
    reg         reg_err;

    nexa_apb_regif #(.ADDR_W(12), .DATA_W(32)) u_regif (
        .clk(clk), .rst_n(rst_n),
        .psel(psel), .penable(penable), .pwrite(pwrite),
        .paddr(paddr), .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata), .pready(pready), .pslverr(pslverr),
        .reg_wr(reg_wr), .reg_rd(reg_rd), .reg_pwrite(reg_pwrite),
        .reg_addr(reg_addr), .reg_wdata(reg_wdata), .reg_wstrb(reg_wstrb),
        .reg_rdata(reg_rdata), .reg_err(reg_err)
    );

    //--------------------------------------------------------------------------
    // Write strobe helpers
    //--------------------------------------------------------------------------
    /* verilator lint_off UNUSEDSIGNAL */
    wire [31:0] strb_mask = {{8{reg_wstrb[3]}}, {8{reg_wstrb[2]}},
                             {8{reg_wstrb[1]}}, {8{reg_wstrb[0]}}};
    wire [31:0] wd_m      = reg_wdata & strb_mask;
    /* verilator lint_on UNUSEDSIGNAL */

    function [31:0] byte_merge;
        input [31:0] old_val;
        input [31:0] new_masked;
        input [31:0] mask;
        begin
            byte_merge = (old_val & ~mask) | new_masked;
        end
    endfunction

    //--------------------------------------------------------------------------
    // Address decode (word-aligned)
    //--------------------------------------------------------------------------
    localparam [6:0] NUM_SRC_7 = NUM_SRC[6:0];
    localparam [2:0] NUM_TGT_3 = NUM_TGT[2:0];
    localparam       HAS_HI_W  = (NUM_SRC >= 32);

    wire        addr_aligned = (reg_addr[1:0] == 2'b00);
    wire [5:0]  prio_id      = reg_addr[7:2];        // 0..63
    /* verilator lint_off CMPCONST */
    wire        prio_in_rng  = ({1'b0, prio_id} <= NUM_SRC_7);
    /* verilator lint_on CMPCONST */
    wire        is_prio      = addr_aligned && (reg_addr[11:8] == 4'h0) && prio_in_rng;
    wire        prio_is_rw   = is_prio && (prio_id != 6'd0);

    wire        word_hi      = reg_addr[2];
    wire        word_ok      = !word_hi || HAS_HI_W;

    wire        is_ip        = addr_aligned && (reg_addr[11:3] == 9'b0001_0000_0) && word_ok; // 0x100/0x104
    wire        is_trig      = addr_aligned && (reg_addr[11:3] == 9'b0001_1000_0) && word_ok; // 0x180/0x184

    wire [1:0]  ie_tgt_idx   = reg_addr[8:7];        // 0x200, 0x280, 0x300, 0x380
    wire        is_ie        = addr_aligned && (reg_addr[11:9] == 3'b001) &&
                               (reg_addr[6:3] == 4'd0) && word_ok &&
                               ({1'b0, ie_tgt_idx} < NUM_TGT_3);

    wire [1:0]  tgt_idx      = reg_addr[4:3];        // 0x800 + t*0x08
    wire        is_tgt       = addr_aligned && (reg_addr[11:5] == 7'b1000_000) &&
                               ({1'b0, tgt_idx} < NUM_TGT_3);
    wire        is_thresh    = is_tgt && ~reg_addr[2];
    wire        is_cc        = is_tgt &&  reg_addr[2];

    wire        is_cap2      = addr_aligned && (reg_addr == 12'hFF8);
    wire        is_cap       = addr_aligned && (reg_addr == 12'hFFC);

    //--------------------------------------------------------------------------
    // Priority registers (packed: source s = 0..NUM_SRC-1 -> ID s+1)
    //--------------------------------------------------------------------------
    reg [NUM_SRC*PRIO_W-1:0] prio_q;

    genvar gs, gt;
    generate
        for (gs = 0; gs < NUM_SRC; gs = gs + 1) begin : g_prio
            localparam [5:0] SRC_ID_6 = gs + 1;
            wire [PRIO_W-1:0] prio_n = reg_wstrb[0] ? reg_wdata[PRIO_W-1:0] : prio_q[gs*PRIO_W +: PRIO_W];

            always @(posedge clk or negedge rst_n) begin
                if (!rst_n)
                    prio_q[gs*PRIO_W +: PRIO_W] <= {PRIO_W{1'b0}};
                else if (reg_wr && prio_is_rw && (prio_id == SRC_ID_6))
                    prio_q[gs*PRIO_W +: PRIO_W] <= prio_n;
            end
        end
    endgenerate

    //--------------------------------------------------------------------------
    // Trigger mode register + shared post-reset arming (saves N*ARM_W FFs!)
    //--------------------------------------------------------------------------
    wire [63:0] trig_mask;
    wire [63:0] trig_pad_w;
    wire        armed_w;

    generate
        if (NUM_SRC == 63) begin : g_tmask63
            assign trig_mask = {{63{1'b1}}, 1'b0};
        end else begin : g_tmaskn
            assign trig_mask = {{(63-NUM_SRC){1'b0}}, {NUM_SRC{1'b1}}, 1'b0};
        end

        if (HAS_EDGE_MODE != 0) begin : g_trig_rw
            localparam ARM_W = (SYNC_STAGES == 0) ? 1 : (SYNC_STAGES + 1);
            reg [ARM_W-1:0] arm_q;

            if (ARM_W == 1) begin : g_arm1
                always @(posedge clk or negedge rst_n) begin
                    if (!rst_n) arm_q <= 1'b0;
                    else        arm_q <= 1'b1;
                end
            end else begin : g_armn
                always @(posedge clk or negedge rst_n) begin
                    if (!rst_n) arm_q <= {ARM_W{1'b0}};
                    else        arm_q <= {arm_q[ARM_W-2:0], 1'b1};
                end
            end
            assign armed_w = arm_q[ARM_W-1];

            reg [63:0] trig_pad_q;
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    trig_pad_q <= 64'd0;
                end else if (reg_wr && is_trig) begin
                    if (!word_hi)
                        trig_pad_q[31:0]  <= byte_merge(trig_pad_q[31:0],  wd_m, strb_mask) & trig_mask[31:0];
                    else
                        trig_pad_q[63:32] <= byte_merge(trig_pad_q[63:32], wd_m, strb_mask) & trig_mask[63:32];
                end
            end
            assign trig_pad_w = trig_pad_q;
        end else begin : g_trig_ro
            assign armed_w    = 1'b0;
            assign trig_pad_w = 64'd0;
        end
    endgenerate

    /* verilator lint_off UNUSEDSIGNAL */
    wire [NUM_SRC-1:0] trig_w = trig_pad_w[NUM_SRC:1];
    /* verilator lint_on UNUSEDSIGNAL */

    //--------------------------------------------------------------------------
    // Gateways (one per usable source ID 1..NUM_SRC)
    //--------------------------------------------------------------------------
    wire [NUM_SRC-1:0] ip_w;
    wire [NUM_SRC-1:0] claim_w;
    wire [NUM_SRC-1:0] complete_w;

    generate
        for (gs = 0; gs < NUM_SRC; gs = gs + 1) begin : g_gw
            nexa_plic_gateway #(
                .SYNC_STAGES   (SYNC_STAGES),
                .HAS_EDGE_MODE (HAS_EDGE_MODE)
            ) u_gw (
                .clk         (clk),
                .rst_n       (rst_n),
                .irq_src_i   (irq_src_i[gs]),
                .armed_i     (armed_w),
                .edge_mode_i (trig_w[gs]),
                .claim_i     (claim_w[gs]),
                .complete_i  (complete_w[gs]),
                .ip_o        (ip_w[gs])
            );
        end
    endgenerate

    // 64-bit padded IP view for clean word0/word1 slicing
    wire [63:0] ip_pad;
    generate
        if (NUM_SRC == 63) begin : g_ip63
            assign ip_pad = {ip_w, 1'b0};
        end else begin : g_ipn
            assign ip_pad = {{(63-NUM_SRC){1'b0}}, ip_w, 1'b0};
        end
    endgenerate

    //--------------------------------------------------------------------------
    // Per-target interrupt enable registers (64-bit padded per target)
    //--------------------------------------------------------------------------
    reg  [NUM_TGT*64-1:0]      ie_pad_q;
    wire [NUM_TGT*NUM_SRC-1:0] ie_flat;

    generate
        for (gt = 0; gt < NUM_TGT; gt = gt + 1) begin : g_ie
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    ie_pad_q[gt*64 +: 64] <= 64'd0;
                end else if (reg_wr && is_ie && (ie_tgt_idx == gt[1:0])) begin
                    if (!word_hi)
                        ie_pad_q[gt*64 +: 32]      <= byte_merge(ie_pad_q[gt*64 +: 32], wd_m, strb_mask) & trig_mask[31:0];
                    else
                        ie_pad_q[gt*64+32 +: 32]   <= byte_merge(ie_pad_q[gt*64+32 +: 32], wd_m, strb_mask) & trig_mask[63:32];
                end
            end

            assign ie_flat[gt*NUM_SRC +: NUM_SRC] = ie_pad_q[gt*64 + 1 +: NUM_SRC];
        end
    endgenerate

    //--------------------------------------------------------------------------
    // Per-target threshold registers
    //--------------------------------------------------------------------------
    reg [NUM_TGT*PRIO_W-1:0] thresh_q;

    generate
        for (gt = 0; gt < NUM_TGT; gt = gt + 1) begin : g_thresh
            wire [PRIO_W-1:0] th_n = reg_wstrb[0] ? reg_wdata[PRIO_W-1:0] : thresh_q[gt*PRIO_W +: PRIO_W];

            always @(posedge clk or negedge rst_n) begin
                if (!rst_n)
                    thresh_q[gt*PRIO_W +: PRIO_W] <= {PRIO_W{1'b0}};
                else if (reg_wr && is_thresh && (tgt_idx == gt[1:0]))
                    thresh_q[gt*PRIO_W +: PRIO_W] <= th_n;
            end
        end
    endgenerate

    //--------------------------------------------------------------------------
    // Atomic SETUP-captured claim ID + complete handshake
    //--------------------------------------------------------------------------
    wire [NUM_TGT*8-1:0] core_claim_id;
    reg  [7:0]           claim_id_mux;
    integer              ti;

    always @* begin
        claim_id_mux = 8'd0;
        for (ti = 0; ti < NUM_TGT; ti = ti + 1)
            if (tgt_idx == ti[1:0])
                claim_id_mux = core_claim_id[ti*8 +: 8];
    end

    wire setup_cc_rd = psel && !penable && !pwrite && is_cc;
    reg  [7:0] pending_claim_id_q;
    reg  [1:0] pending_claim_tgt_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pending_claim_id_q  <= 8'd0;
            pending_claim_tgt_q <= 2'd0;
        end else if (setup_cc_rd) begin
            pending_claim_id_q  <= claim_id_mux;
            pending_claim_tgt_q <= tgt_idx;
        end
    end

    wire [NUM_TGT-1:0]   claim_rd;
    wire [NUM_TGT*8-1:0] claim_id_to_core;
    wire [NUM_TGT-1:0]   compl_wr;
    wire [NUM_TGT*8-1:0] compl_id;

    generate
        for (gt = 0; gt < NUM_TGT; gt = gt + 1) begin : g_cc
            assign claim_rd[gt]                 = reg_rd && is_cc && (tgt_idx == gt[1:0]) &&
                                                  (pending_claim_tgt_q == gt[1:0]) &&
                                                  (pending_claim_id_q != 8'd0);
            assign claim_id_to_core[gt*8 +: 8]  = pending_claim_id_q;
            assign compl_wr[gt]                 = reg_wr && is_cc && (tgt_idx == gt[1:0]);
            assign compl_id[gt*8 +: 8]          = wd_m[7:0];
        end
    endgenerate

    //--------------------------------------------------------------------------
    // PLIC core
    //--------------------------------------------------------------------------
    nexa_plic_core #(
        .NUM_SRC  (NUM_SRC),
        .NUM_TGT  (NUM_TGT),
        .PRIO_W   (PRIO_W),
        .PIPE_ARB (PIPE_ARB)
    ) u_core (
        .clk        (clk),
        .rst_n      (rst_n),
        .ip_i       (ip_w),
        .prio_i     (prio_q),
        .claim_o    (claim_w),
        .complete_o (complete_w),
        .ie_i       (ie_flat),
        .thresh_i   (thresh_q),
        .claim_rd_i (claim_rd),
        .claim_id_i (claim_id_to_core),
        .compl_wr_i (compl_wr),
        .compl_id_i (compl_id),
        .claim_id_o (core_claim_id),
        .eip_o      (eip_o)
    );

    //--------------------------------------------------------------------------
    // Read mux (combinational in reg_addr / reg_pwrite only for u_regif)
    //--------------------------------------------------------------------------
    localparam [7:0] CAP_NSRC = NUM_SRC[7:0];
    localparam [3:0] CAP_NTGT = NUM_TGT[3:0];
    localparam [3:0] CAP_PW   = PRIO_W[3:0];
    localparam       CAP_EDGE = (HAS_EDGE_MODE != 0) ? 1'b1 : 1'b0;
    localparam       CAP_PIPE = (PIPE_ARB != 0)      ? 1'b1 : 1'b0;

    reg [31:0] prio_rdata;
    reg [31:0] ie_rdata;
    reg [31:0] thresh_rdata;
    integer    si;

    always @* begin
        prio_rdata = 32'd0;
        for (si = 0; si < NUM_SRC; si = si + 1)
            if ({26'd0, prio_id} == (si + 1))
                prio_rdata = {{(32-PRIO_W){1'b0}}, prio_q[si*PRIO_W +: PRIO_W]};

        ie_rdata = 32'd0;
        for (ti = 0; ti < NUM_TGT; ti = ti + 1)
            if (ie_tgt_idx == ti[1:0])
                ie_rdata = word_hi ? ie_pad_q[ti*64+32 +: 32] : ie_pad_q[ti*64 +: 32];

        thresh_rdata = 32'd0;
        for (ti = 0; ti < NUM_TGT; ti = ti + 1)
            if (tgt_idx == ti[1:0])
                thresh_rdata = {{(32-PRIO_W){1'b0}}, thresh_q[ti*PRIO_W +: PRIO_W]};
    end

    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;

        if (is_cap) begin
            reg_rdata = {16'h504C, CAP_PW, CAP_NTGT, CAP_NSRC};
            reg_err   = reg_pwrite;
        end else if (is_cap2) begin
            reg_rdata = {30'd0, CAP_PIPE, CAP_EDGE};
            reg_err   = reg_pwrite;
        end else if (is_prio) begin
            reg_rdata = prio_rdata;
            reg_err   = (prio_id == 6'd0) & reg_pwrite;
        end else if (is_ip) begin
            reg_rdata = word_hi ? ip_pad[63:32] : ip_pad[31:0];
            reg_err   = reg_pwrite;
        end else if (is_trig) begin
            reg_rdata = word_hi ? trig_pad_w[63:32] : trig_pad_w[31:0];
            if (HAS_EDGE_MODE == 0)
                reg_err = reg_pwrite;
        end else if (is_ie) begin
            reg_rdata = ie_rdata;
        end else if (is_thresh) begin
            reg_rdata = thresh_rdata;
        end else if (is_cc) begin
            reg_rdata = {24'd0, claim_id_mux};
        end else begin
            reg_err   = 1'b1;
        end
    end

endmodule
