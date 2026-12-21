//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_dshot_tx.v
//  Module      : nexa_dshot_tx
//  Description : DShot frame transmitter for N_CH channels with one shared bit
//                timer. A frame is sent every frame_per_i clocks:
//                  16 bits, MSB first = {11-bit command, 1 telemetry bit, 4-bit CRC}
//                  CRC = (p ^ (p >> 4) ^ (p >> 8)) & 0xF with p = {command, tlm}
//                A bit lasts bit_per_i clocks; the line is high for t1h_i clocks
//                for a 1 and t0h_i clocks for a 0, then low until the next bit.
//                After the 16th bit the line stays idle until the next frame.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Notes       : - cmd_i is latched at the start of every frame, so a command
//                  that changes during a frame never corrupts it.
//                - inv_i[ch] = 1 is the inverted DShot used for bidirectional
//                  telemetry: the line idles high, every level is inverted and
//                  the CRC is inverted. (Only the transmit side lives here; the
//                  RPM capture is a separate block.)
//                - Outputs are registers (glitch-free). All channels are sent
//                  at the same time, which keeps the RPM replies aligned.
//                - A frame timer tick that arrives while a frame is still being
//                  sent is skipped and reported on late_o (frame_per_i is shorter
//                  than 16 * bit_per_i).
//                - While en_i = 0 the lines idle (low, or high when inverted).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_dshot_tx #(
    parameter N_CH = 4
) (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 en_i,

    input  wire [15:0]          bit_per_i,        // clocks per bit
    input  wire [15:0]          t0h_i,            // high time of a 0
    input  wire [15:0]          t1h_i,            // high time of a 1
    input  wire [19:0]          frame_per_i,      // clocks between frame starts

    input  wire [N_CH*11-1:0]   cmd_i,            // command per channel
    input  wire [N_CH-1:0]      tlm_i,            // telemetry request bit per channel
    input  wire [N_CH-1:0]      inv_i,            // inverted DShot per channel

    output reg  [N_CH-1:0]      out_o,
    output reg                  frame_o,          // 1-clock pulse: a frame starts
    output reg                  late_o,           // 1-clock pulse: a frame was skipped
    output wire                 busy_o
);

    reg [19:0]        fcnt_q;
    reg               run_q;
    reg [15:0]        bt_q;
    reg [3:0]         bit_q;
    reg [N_CH*16-1:0] frm_q;

    assign busy_o = run_q;

    wire tick = (fcnt_q >= frame_per_i - 20'd1);

    integer c_frm, c_out;
    reg [11:0] pkt;
    reg [3:0]  crc;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fcnt_q  <= 20'd0;
            run_q   <= 1'b0;
            bt_q    <= 16'd0;
            bit_q   <= 4'd0;
            frame_o <= 1'b0;
            late_o  <= 1'b0;
        end else begin
            frame_o <= 1'b0;
            late_o  <= 1'b0;
            if (!en_i) begin
                run_q  <= 1'b0;
                fcnt_q <= frame_per_i - 20'd1;          // the first frame starts right after enable
            end else begin
                if (tick) fcnt_q <= 20'd0;
                else      fcnt_q <= fcnt_q + 20'd1;

                if (tick && !run_q) begin
                    run_q   <= 1'b1;
                    bt_q    <= 16'd0;
                    bit_q   <= 4'd0;
                    frame_o <= 1'b1;
                end else begin
                    if (tick) late_o <= 1'b1;
                    if (run_q) begin
                        if (bt_q >= bit_per_i - 16'd1) begin
                            bt_q <= 16'd0;
                            if (bit_q == 4'd15) run_q <= 1'b0;
                            else                bit_q <= bit_q + 4'd1;
                        end else begin
                            bt_q <= bt_q + 16'd1;
                        end
                    end
                end
            end
        end
    end

    // frames: latched at the start of a frame
    always @(posedge clk) begin
        if (en_i && tick && !run_q) begin
            for (c_frm = 0; c_frm < N_CH; c_frm = c_frm + 1) begin
                pkt = {cmd_i[c_frm*11 +: 11], tlm_i[c_frm]};
                crc = pkt[3:0] ^ pkt[7:4] ^ pkt[11:8];
                if (inv_i[c_frm]) crc = ~crc;
                frm_q[c_frm*16 +: 16] <= {pkt, crc};
            end
        end
    end

    // line levels (registered)
    reg        bv;
    reg [15:0] hi;
    reg        raw;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            out_o <= {N_CH{1'b0}};
        end else begin
            for (c_out = 0; c_out < N_CH; c_out = c_out + 1) begin
                bv  = frm_q[c_out*16 + 15 - bit_q];
                hi  = bv ? t1h_i : t0h_i;
                raw = run_q && (bt_q < hi);
                out_o[c_out] <= raw ^ inv_i[c_out];
            end
        end
    end

endmodule