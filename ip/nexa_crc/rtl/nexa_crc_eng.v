//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_crc_eng.v
//  Module      : nexa_crc_eng
//  Description : CRC engine. One 32-bit register holds the CRC LEFT-JUSTIFIED
//                (a W-bit CRC lives in bits [31:32-W], the rest stays 0), so the
//                feedback bit is always bit 31 whatever the width. Each clock it
//                consumes UNROLL message bits, MSB first:
//                    fb  = crc[31] ^ bit;   crc = (crc << 1) ^ (poly_j & {32{fb}})
//                A command is either INIT (load crc_q) or DATA (1..4 bytes,
//                byte 0 first). Bytes are bit-reversed on load when refin_i = 1,
//                which turns the LSB-first (reflected) convention into the same
//                MSB-first datapath.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Notes       : - UNROLL in {1,2,4,8}: bits per clock. Comb depth = UNROLL XOR
//                  levels; area ~ UNROLL x 32 AND/XOR. Every byte is a whole
//                  number of passes, so no partial step logic is needed.
//                - A DATA command of n bytes costs 1 load clock + 8n/UNROLL clocks.
//                - cmd_pop_o: 1-clk pulse when a command is taken (idle & cmd_vld_i).
//                  An INIT command completes in that same clock.
//                - poly_j_i / init_j_i are left-justified by nexa_crc_align and
//                  must be stable while busy_o (the parent locks the config).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_crc_eng #(
    parameter UNROLL = 8                // bits per clock: 1, 2, 4 or 8
) (
    input  wire        clk,
    input  wire        rst_n,

    input  wire [31:0] poly_j_i,        // left-justified polynomial
    input  wire [31:0] init_j_i,        // left-justified initial value
    input  wire        refin_i,         // 1 = each input byte is used LSB first

    // command (FIFO head)
    input  wire        cmd_vld_i,
    input  wire        cmd_init_i,      // 1 = INIT, 0 = DATA
    input  wire [1:0]  cmd_nm1_i,       // DATA: number of bytes - 1
    input  wire [31:0] cmd_data_i,      // DATA: byte 0 in [7:0]
    output wire        cmd_pop_o,

    output wire        busy_o,
    output wire [31:0] crc_o            // left-justified running CRC
);

    localparam [5:0] UNR = UNROLL[5:0];

    reg [31:0] crc_q;
    reg [31:0] sh_q;                    // bits still to consume, next one at bit 31 (no reset)
    reg [5:0]  left_q;                  // bits still to consume

    wire idle = (left_q == 6'd0);

    //--------------------------------------------------------------------------
    // Byte arrangement: byte 0 into the top slot, optionally bit-reversed
    //--------------------------------------------------------------------------
    function [7:0] rev8;
        input [7:0] x;
        integer i;
        begin
            for (i = 0; i < 8; i = i + 1) rev8[7-i] = x[i];
        end
    endfunction

    wire [7:0] b0 = refin_i ? rev8(cmd_data_i[7:0])   : cmd_data_i[7:0];
    wire [7:0] b1 = refin_i ? rev8(cmd_data_i[15:8])  : cmd_data_i[15:8];
    wire [7:0] b2 = refin_i ? rev8(cmd_data_i[23:16]) : cmd_data_i[23:16];
    wire [7:0] b3 = refin_i ? rev8(cmd_data_i[31:24]) : cmd_data_i[31:24];
    wire [31:0] arranged = {b0, b1, b2, b3};

    wire [2:0] nbytes = {1'b0, cmd_nm1_i} + 3'd1;

    //--------------------------------------------------------------------------
    // UNROLL serial steps in one clock
    //--------------------------------------------------------------------------
    function [31:0] step;
        input [31:0]        c;
        input [UNROLL-1:0]  d;          // d[UNROLL-1] is consumed first
        input [31:0]        p;
        integer i;
        reg [31:0] t;
        reg        fb;
        begin
            t = c;
            for (i = UNROLL-1; i >= 0; i = i - 1) begin
                fb = t[31] ^ d[i];
                t  = {t[30:0], 1'b0} ^ (p & {32{fb}});
            end
            step = t;
        end
    endfunction

    wire [UNROLL-1:0] d_top   = sh_q[31 -: UNROLL];
    wire [31:0]       crc_nxt = step(crc_q, d_top, poly_j_i);

    //--------------------------------------------------------------------------
    // Control
    //--------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            crc_q  <= 32'd0;
            left_q <= 6'd0;
        end else if (!idle) begin
            crc_q  <= crc_nxt;
            left_q <= left_q - UNR;
        end else if (cmd_vld_i) begin
            if (cmd_init_i) crc_q  <= init_j_i;
            else            left_q <= {nbytes, 3'b000};
        end
    end

    // The bit stream register has NO reset (32 flops without a reset pin, less
    // area and a lighter reset tree): it is always loaded before it is used, and
    // left_q = 0 after reset keeps the engine idle until then.
    always @(posedge clk) begin
        if (!idle)                          sh_q <= sh_q << UNR;
        else if (cmd_vld_i && !cmd_init_i)  sh_q <= arranged;
    end

    assign cmd_pop_o = idle & cmd_vld_i;
    assign busy_o    = ~idle;
    assign crc_o     = crc_q;

    //--------------------------------------------------------------------------
    // Simulation-only protocol checks (ignored by synthesis)
    //--------------------------------------------------------------------------
`ifndef SYNTHESIS
    integer chk_err;
    reg     chk_rdy_q;
    initial chk_err = 0;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) chk_rdy_q <= 1'b0;
        else        chk_rdy_q <= 1'b1;
    end

    always @(posedge clk) begin
        if (chk_rdy_q) begin
            if ((left_q & (UNR - 6'd1)) != 6'd0) begin
                chk_err <= chk_err + 1;
                $display("[%0t] nexa_crc_eng ASSERT: bits left (%0d) not a multiple of UNROLL", $time, left_q);
            end
            if (left_q > 6'd32) begin
                chk_err <= chk_err + 1;
                $display("[%0t] nexa_crc_eng ASSERT: bits left beyond 32", $time);
            end
        end
    end
`endif

endmodule
