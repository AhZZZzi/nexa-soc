//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_async_fifo.v
//  Module      : nexa_async_fifo
//  Description : Asynchronous FIFO (two clock domains), Gray-code pointers.
//                Write side: wr_en / full (registered). A write while full is
//                dropped and reported by a toggle (drop_tgl_o).
//                Read side : valid/ready stream with a registered data output.
//  Clock/Reset : wclk / wrst_n and rclk / rrst_n (each async assert,
//                active-low, synchronised to its own clock by the parent)
//  Version     : 1.0
//  Parameters  : DATA_W      payload width (e.g. 33 = {last, data[31:0]})
//                ADDR_W      depth = 2**ADDR_W words, ADDR_W >= 2
//                SYNC_STAGES synchroniser depth (2 or 3)
//                LEVEL_EN    1 = rd_level_o gives the words waiting in the
//                            memory (conservative); 0 = tied to 0, no logic
//  Pipeline    : memory -> output register (rd_data_o). Pointer, full and
//                empty flags are registered; no combinational path from a
//                pin to the memory or between the two clock domains.
//  Notes       : - Memory is an isolated register array (one write always
//                  block, one read always block). For ASIC replace it with an
//                  SRAM / latch macro: the pointer logic does not change.
//                - drop_tgl_o is valid for drop events spaced by at least
//                  SYNC_STAGES+1 cycles of the destination clock; the parent
//                  synchronises it with nexa_cdc_sync and detects the edge.
//                - rd_level_o never counts the word already in rd_data_o.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_async_fifo #(
    parameter DATA_W      = 33,
    parameter ADDR_W      = 6,
    parameter SYNC_STAGES = 2,
    parameter LEVEL_EN    = 0
) (
    // ---------------- write domain ----------------
    input  wire                 wclk,
    input  wire                 wrst_n,
    input  wire                 wr_en_i,
    input  wire [DATA_W-1:0]    wr_data_i,
    output reg                  full_o,
    output reg                  drop_tgl_o,

    // ---------------- read domain ----------------
    input  wire                 rclk,
    input  wire                 rrst_n,
    output reg                  rd_valid_o,
    input  wire                 rd_ready_i,
    output reg  [DATA_W-1:0]    rd_data_o,
    output wire [ADDR_W:0]      rd_level_o
);

    localparam DEPTH = 1 << ADDR_W;
    localparam PTR_W = ADDR_W + 1;

    // synthesis translate_off
    initial begin
        if (ADDR_W < 2) begin
            $display("nexa_async_fifo: ADDR_W must be >= 2");
            $finish;
        end
    end
    // synthesis translate_on

    //--------------------------------------------------------------------------
    // Storage (isolated: swap for a macro in ASIC)
    //--------------------------------------------------------------------------
    reg [DATA_W-1:0] mem [0:DEPTH-1];

    //--------------------------------------------------------------------------
    // Write domain
    //--------------------------------------------------------------------------
    reg  [PTR_W-1:0] wbin_q, wgray_q;
    wire [PTR_W-1:0] rgray_w;                         // read pointer, in wclk

    wire             wr_fire = wr_en_i & ~full_o;
    wire [PTR_W-1:0] wbin_n  = wbin_q + {{(PTR_W-1){1'b0}}, wr_fire};
    wire [PTR_W-1:0] wgray_n = (wbin_n >> 1) ^ wbin_n;

    // full when the next write pointer equals the read pointer with the two
    // MSBs inverted
    wire full_n = (wgray_n == {~rgray_w[PTR_W-1:PTR_W-2], rgray_w[PTR_W-3:0]});

    always @(posedge wclk) begin
        if (wr_fire) mem[wbin_q[ADDR_W-1:0]] <= wr_data_i;
    end

    always @(posedge wclk or negedge wrst_n) begin
        if (!wrst_n) begin
            wbin_q     <= {PTR_W{1'b0}};
            wgray_q    <= {PTR_W{1'b0}};
            full_o     <= 1'b0;
            drop_tgl_o <= 1'b0;
        end else begin
            wbin_q  <= wbin_n;
            wgray_q <= wgray_n;
            full_o  <= full_n;
            if (wr_en_i & full_o) drop_tgl_o <= ~drop_tgl_o;
        end
    end

    //--------------------------------------------------------------------------
    // Read domain
    //--------------------------------------------------------------------------
    reg  [PTR_W-1:0] rbin_q, rgray_q;
    reg              empty_q;
    wire [PTR_W-1:0] wgray_r;                         // write pointer, in rclk

    // pull a word from memory when the output register is free or is being
    // consumed in this cycle
    wire             core_rd = ~empty_q & (~rd_valid_o | rd_ready_i);
    wire [PTR_W-1:0] rbin_n  = rbin_q + {{(PTR_W-1){1'b0}}, core_rd};
    wire [PTR_W-1:0] rgray_n = (rbin_n >> 1) ^ rbin_n;
    wire             empty_n = (rgray_n == wgray_r);

    always @(posedge rclk) begin
        if (core_rd) rd_data_o <= mem[rbin_q[ADDR_W-1:0]];
    end

    always @(posedge rclk or negedge rrst_n) begin
        if (!rrst_n) begin
            rbin_q     <= {PTR_W{1'b0}};
            rgray_q    <= {PTR_W{1'b0}};
            empty_q    <= 1'b1;
            rd_valid_o <= 1'b0;
        end else begin
            rbin_q  <= rbin_n;
            rgray_q <= rgray_n;
            empty_q <= empty_n;
            if (core_rd)                      rd_valid_o <= 1'b1;
            else if (rd_valid_o & rd_ready_i) rd_valid_o <= 1'b0;
        end
    end

    //--------------------------------------------------------------------------
    // Pointer synchronisers (Gray code: one bit changes at a time)
    //--------------------------------------------------------------------------
    nexa_cdc_sync #(.WIDTH(PTR_W), .STAGES(SYNC_STAGES)) u_sync_r2w (
        .clk(wclk), .rst_n(wrst_n), .d_i(rgray_q), .q_o(rgray_w)
    );

    nexa_cdc_sync #(.WIDTH(PTR_W), .STAGES(SYNC_STAGES)) u_sync_w2r (
        .clk(rclk), .rst_n(rrst_n), .d_i(wgray_q), .q_o(wgray_r)
    );

    //--------------------------------------------------------------------------
    // Optional fill level (read domain, registered, conservative)
    //--------------------------------------------------------------------------
    generate
        if (LEVEL_EN != 0) begin : g_level
            function [PTR_W-1:0] g2b;
                input [PTR_W-1:0] g;
                integer           i;
                reg [PTR_W-1:0]   b;
                begin
                    b[PTR_W-1] = g[PTR_W-1];
                    for (i = PTR_W-2; i >= 0; i = i - 1)
                        b[i] = b[i+1] ^ g[i];
                    g2b = b;
                end
            endfunction

            reg [PTR_W-1:0] lvl_q;
            always @(posedge rclk or negedge rrst_n) begin
                if (!rrst_n) lvl_q <= {PTR_W{1'b0}};
                else         lvl_q <= g2b(wgray_r) - rbin_q;
            end
            assign rd_level_o = lvl_q;
        end else begin : g_nolevel
            assign rd_level_o = {PTR_W{1'b0}};
        end
    endgenerate

endmodule
