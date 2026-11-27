//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_dvp_gen.v
//  Module      : nexa_dvp_gen
//  Description : Synthesizable DVP test-pattern generator (a fake camera).
//                Produces VSYNC / HREF / DATA with the OV2640-style timing:
//                VSYNC at the blank level for V_BLANK lines, then HEIGHT
//                active lines of WIDTH pixels, H_GAP idle cycles per line.
//                Pixel value = (x + row) mod 256, x = column, row = line
//                index inside the active area (RAW8, FMT = 0).
//  Clock/Reset : pclk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Notes       : - Used both as the simulation DVP model and, inside the FPGA
//                  top, as a camera stand-in before real hardware is wired.
//                - All outputs are registers. Free runs while en_i = 1; when
//                  en_i = 0 the counters are cleared and the outputs idle at
//                  the blank level.
//                - WIDTH, HEIGHT, H_GAP, V_BLANK must fit in 16 bits.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_dvp_gen #(
    parameter WIDTH             = 320,
    parameter HEIGHT            = 240,
    parameter H_GAP             = 16,
    parameter V_BLANK           = 4,
    parameter VSYNC_BLANK_LEVEL = 1
) (
    input  wire       pclk,
    input  wire       rst_n,
    input  wire       en_i,

    output reg        vsync_o,
    output reg        href_o,
    output reg  [7:0] data_o
);

    localparam        BLK      = (VSYNC_BLANK_LEVEL != 0) ? 1'b1 : 1'b0;
    localparam [15:0] LINE_LEN = WIDTH + H_GAP;
    localparam [15:0] N_LINES  = V_BLANK + HEIGHT;
    localparam [15:0] VB       = V_BLANK;
    localparam [15:0] WD       = WIDTH;
    localparam [7:0]  ROW_OFS  = (256 - (V_BLANK % 256)) % 256;

    reg [15:0] x_q, y_q;

    always @(posedge pclk or negedge rst_n) begin
        if (!rst_n) begin
            x_q     <= 16'd0;
            y_q     <= 16'd0;
            vsync_o <= BLK;
            href_o  <= 1'b0;
        end else if (!en_i) begin
            x_q     <= 16'd0;
            y_q     <= 16'd0;
            vsync_o <= BLK;
            href_o  <= 1'b0;
        end else begin
            if (x_q == LINE_LEN - 16'd1) begin
                x_q <= 16'd0;
                y_q <= (y_q == N_LINES - 16'd1) ? 16'd0 : (y_q + 16'd1);
            end else begin
                x_q <= x_q + 16'd1;
            end
            vsync_o <= (y_q < VB) ? BLK : ~BLK;
            href_o  <= (y_q >= VB) && (x_q < WD);
        end
    end

    // data register: no reset, qualified by href_o
    always @(posedge pclk) data_o <= x_q[7:0] + y_q[7:0] + ROW_OFS;

endmodule
