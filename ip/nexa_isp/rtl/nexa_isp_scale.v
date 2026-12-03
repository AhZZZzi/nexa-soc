//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_isp_scale.v
//  Module      : nexa_isp_scale
//  Description : Crop + box-average downscaler on a raster-order grey stream.
//                Output pixel (i, j) is the average of the SX x SY box whose
//                top-left input pixel is (X0 + i*SX, Y0 + j*SY), for
//                i < W_OUT, j < H_OUT. Everything outside the crop window is
//                ignored. The average is (sum * RECIP + 32768) >> 16 with
//                RECIP = round(65536 / (SX*SY)), clamped to 255.
//  Clock/Reset : clk / rst_n (async assert, active-low). Only the control
//                registers are reset; data registers and the line buffer are
//                not.
//  Version     : 1.0
//  Pipeline    : one input pixel per clock, fully registered:
//                  S1 coordinates / window flags      S2 horizontal sum, events
//                  S3 line buffer read-modify-write   S4 last row of a box
//                  S5 multiply by RECIP               S6 round, clamp, output
//                An output pixel appears 5 clocks after the input pixel that
//                completes its box; wd_o (word done) appears with the same
//                latency for every pixel marked in_eow_i.
//  Notes       : - SX, SY in 1..16 and W_OUT <= 2**LB_AW (checked by the top).
//                - The line buffer keeps one 16-bit partial sum per output
//                  column. Consecutive events never address the same entry
//                  except with W_OUT = 1; that case is covered by a forwarding
//                  register.
//                - start_i (1 clock, before the first pixel) restarts all
//                  counters; the configuration must be stable during a frame.
//                - x_end_i / y_end_i are exclusive: X0 + W_OUT*SX and
//                  Y0 + H_OUT*SY, computed once by the top.
//                - Pixels beyond y = H_IN or padding after the last real pixel
//                  of the frame fall outside the window and are ignored.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_isp_scale #(
    parameter LB_AW = 7                     // line buffer: 2**LB_AW columns
) (
    input  wire                 clk,
    input  wire                 rst_n,

    input  wire                 start_i,

    // configuration (static during a frame)
    input  wire [11:0]          w_in_i,
    input  wire [11:0]          x0_i,
    input  wire [11:0]          x_end_i,
    input  wire [11:0]          y0_i,
    input  wire [11:0]          y_end_i,
    input  wire [4:0]           sx_i,
    input  wire [4:0]           sy_i,
    input  wire [LB_AW:0]       w_out_i,
    input  wire [11:0]          h_out_i,
    input  wire [16:0]          recip_i,

    // grey pixel input
    input  wire                 in_valid_i,
    input  wire [7:0]           in_data_i,
    input  wire                 in_eow_i,

    // downscaled pixel output
    output reg                  out_valid_o,
    output reg  [7:0]           out_data_o,
    output reg                  out_last_o,
    output reg                  wd_o
);

    //--------------------------------------------------------------------------
    // S1: input coordinates and window flags
    //--------------------------------------------------------------------------
    reg [11:0] x_q, y_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            x_q <= 12'd0;
            y_q <= 12'd0;
        end else if (start_i) begin
            x_q <= 12'd0;
            y_q <= 12'd0;
        end else if (in_valid_i) begin
            if (x_q == w_in_i - 12'd1) begin
                x_q <= 12'd0;
                if (y_q != 12'hFFF) y_q <= y_q + 12'd1;
            end else begin
                x_q <= x_q + 12'd1;
            end
        end
    end

    reg        v1_q, w1_q, inx1_q, iny1_q, xf1_q, xl1_q, yf1_q;
    reg [7:0]  d1_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v1_q <= 1'b0; w1_q <= 1'b0;
        end else begin
            v1_q <= in_valid_i;
            w1_q <= in_valid_i & in_eow_i;
        end
    end

    always @(posedge clk) begin
        d1_q   <= in_data_i;
        inx1_q <= (x_q >= x0_i) && (x_q < x_end_i);
        iny1_q <= (y_q >= y0_i) && (y_q < y_end_i);
        xf1_q  <= (x_q == x0_i);
        xl1_q  <= (x_q == x_end_i - 12'd1);
        yf1_q  <= (y_q == y0_i);
    end

    //--------------------------------------------------------------------------
    // S2: horizontal box sum, column / row bookkeeping, events
    //--------------------------------------------------------------------------
    reg [4:0]       sxc_q, syc_q;
    reg [LB_AW:0]   ocol_q;
    reg [11:0]      orow_q;
    reg [11:0]      hs_q;

    wire        inbox   = v1_q & inx1_q & iny1_q;
    wire        boxst   = xf1_q & yf1_q;                    // first pixel of the box
    wire [4:0]  sxc_c   = xf1_q ? 5'd0 : sxc_q;
    wire [LB_AW:0] ocol_c = xf1_q ? {(LB_AW+1){1'b0}} : ocol_q;
    wire [4:0]  syc_c   = boxst ? 5'd0 : syc_q;
    wire [11:0] orow_c  = boxst ? 12'd0 : orow_q;
    wire [11:0] hs_n    = (sxc_c == 5'd0) ? {4'd0, d1_q} : (hs_q + {4'd0, d1_q});
    wire        col_done = (sxc_c == sx_i - 5'd1);
    wire        row_last = (syc_c == sy_i - 5'd1);

    reg          ev_v_q, ev_first_q, ev_last_q, ev_lastpx_q, w2_q;
    reg [LB_AW:0] ev_ocol_q;
    reg [11:0]   ev_hs_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sxc_q  <= 5'd0;  syc_q <= 5'd0;
            ocol_q <= {(LB_AW+1){1'b0}};
            orow_q <= 12'd0;
            ev_v_q <= 1'b0;
            w2_q   <= 1'b0;
        end else begin
            w2_q   <= w1_q;
            ev_v_q <= inbox & col_done;
            if (start_i) begin
                sxc_q  <= 5'd0;  syc_q <= 5'd0;
                ocol_q <= {(LB_AW+1){1'b0}};
                orow_q <= 12'd0;
            end else if (inbox) begin
                if (col_done) begin
                    sxc_q  <= 5'd0;
                    ocol_q <= ocol_c + {{LB_AW{1'b0}}, 1'b1};
                end else begin
                    sxc_q  <= sxc_c + 5'd1;
                    ocol_q <= ocol_c;
                end
                if (xl1_q) begin                              // last column of the box row
                    if (row_last) begin
                        syc_q  <= 5'd0;
                        orow_q <= orow_c + 12'd1;
                    end else begin
                        syc_q  <= syc_c + 5'd1;
                        orow_q <= orow_c;
                    end
                end else begin
                    syc_q  <= syc_c;
                    orow_q <= orow_c;
                end
            end
        end
    end

    always @(posedge clk) begin
        if (inbox) begin
            hs_q        <= hs_n;
            ev_hs_q     <= hs_n;
            ev_ocol_q   <= ocol_c;
            ev_first_q  <= (syc_c == 5'd0);
            ev_last_q   <= row_last;
            ev_lastpx_q <= row_last && (ocol_c == w_out_i - {{LB_AW{1'b0}}, 1'b1})
                                    && (orow_c == h_out_i - 12'd1);
        end
    end

    //--------------------------------------------------------------------------
    // S3: line buffer read-modify-write (read issued from the S2 registers)
    //--------------------------------------------------------------------------
    wire [15:0] lb_rdata;
    reg          v3_q, first3_q, last3_q, lastpx3_q, w3_q;
    reg [LB_AW:0] ocol3_q;
    reg [11:0]   hs3_q;

    reg          wv_q;                                     // forwarding: previous write
    reg [LB_AW:0] wocol_q;
    reg [15:0]   wsum_q;

    wire [15:0] sum3;                       // declared before first use (assigned below)
    wire        lb_we;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v3_q <= 1'b0; w3_q <= 1'b0; wv_q <= 1'b0;
        end else begin
            v3_q <= ev_v_q;
            w3_q <= w2_q;
            wv_q <= lb_we;
        end
    end

    always @(posedge clk) begin
        first3_q  <= ev_first_q;
        last3_q   <= ev_last_q;
        lastpx3_q <= ev_lastpx_q;
        ocol3_q   <= ev_ocol_q;
        hs3_q     <= ev_hs_q;
        wocol_q   <= ocol3_q;
        wsum_q    <= sum3;
    end

    wire        fwd   = wv_q && (wocol_q == ocol3_q);
    wire [15:0] prev  = first3_q ? 16'd0 : (fwd ? wsum_q : lb_rdata);
    assign sum3  = prev + {4'd0, hs3_q};
    assign lb_we = v3_q & ~last3_q;

    nexa_ram_sdp #(.DATA_W(16), .ADDR_W(LB_AW)) u_lb (
        .clk(clk),
        .we_i(lb_we), .waddr_i(ocol3_q[LB_AW-1:0]), .wdata_i(sum3),
        .raddr_i(ev_ocol_q[LB_AW-1:0]), .rdata_o(lb_rdata)
    );

    //--------------------------------------------------------------------------
    // S4 .. S6: complete boxes -> average
    //--------------------------------------------------------------------------
    reg          v4_q, lastpx4_q, w4_q, v5_q, lastpx5_q, w5_q;
    reg [15:0]   sum4_q;
    reg [32:0]   prod_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v4_q <= 1'b0; w4_q <= 1'b0; v5_q <= 1'b0; w5_q <= 1'b0;
            out_valid_o <= 1'b0; wd_o <= 1'b0; out_last_o <= 1'b0;
        end else begin
            v4_q <= v3_q & last3_q;
            w4_q <= w3_q;
            v5_q <= v4_q;
            w5_q <= w4_q;
            out_valid_o <= v5_q;
            out_last_o  <= v5_q & lastpx5_q;
            wd_o        <= w5_q;
        end
    end

    wire [32:0] rnd = prod_q + 33'd32768;
    wire [16:0] avg = rnd[32:16];

    always @(posedge clk) begin
        sum4_q    <= sum3;
        lastpx4_q <= lastpx3_q;
        prod_q    <= sum4_q * recip_i;
        lastpx5_q <= lastpx4_q;
        out_data_o <= (avg > 17'd255) ? 8'd255 : avg[7:0];
    end

endmodule
