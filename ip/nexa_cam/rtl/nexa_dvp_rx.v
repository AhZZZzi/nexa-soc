//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_dvp_rx.v
//  Module      : nexa_dvp_rx
//  Description : DVP camera receiver. Samples VSYNC/HREF/DATA on PCLK, finds
//                frame boundaries, converts bytes to pixels (FMT), packs the
//                pixels into 32-bit words (first pixel in the lowest lane) and
//                tags the last word of each frame.
//  Clock/Reset : pclk / rst_n (async assert, active-low; rst_n must already be
//                synchronised to pclk by the parent). Only control registers
//                are reset; data registers are not (smaller, less reset load).
//  Version     : 1.2
//  Pipeline    : pin -> stage0 regs -> byte->pixel regs -> packer -> hold ->
//                output regs. Every output is a register.
//  Notes       : - FMT = 0 RAW8        : every byte is one 8-bit pixel
//                  FMT = 1 Y_FROM_YUYV : keep bytes 0,2,4.. of each line
//                  FMT = 2 RAW16       : two bytes form one 16-bit pixel,
//                                        first byte = high byte (RGB565)
//                - VSYNC_BLANK_LEVEL = 1 : VSYNC high is vertical blanking
//                  (OV2640 default). HREF_ACTIVE_LEVEL = 1 : HREF high = line.
//                - en_i must be synchronised to pclk by the parent. It is
//                  sampled at frame start only: a frame is captured entirely
//                  or not at all.
//                - A partial last word is completed by shifting in zero
//                  pixels, so unused lanes are 0.
//                - frame_*_tgl_o toggle on every event (use a 2-FF
//                  synchroniser + edge detect in the other clock domain).
//                  last_pix_o only changes at frame end: read it after the
//                  synchronised frame_done toggle.
//                - No back-pressure: the parent must absorb wr_valid_o.
//                - Data registers are not reset: wr_data_o is X in simulation
//                  until the first word, qualify it with wr_valid_o.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_dvp_rx #(
    parameter VSYNC_BLANK_LEVEL = 1,
    parameter HREF_ACTIVE_LEVEL = 1,
    parameter FMT               = 0,     // 0 RAW8, 1 Y from YUYV, 2 RAW16
    parameter PIXCNT_W          = 20     // enough for 640x480 = 307200
) (
    input  wire                 pclk,
    input  wire                 rst_n,

    // control (pclk domain)
    input  wire                 en_i,

    // DVP pins
    input  wire                 vsync_i,
    input  wire                 href_i,
    input  wire [7:0]           data_i,

    // packed word stream (pclk domain, all registered)
    output reg  [31:0]          wr_data_o,
    output reg                  wr_valid_o,
    output reg                  wr_last_o,

    // events / status (pclk domain, registered)
    output reg                  frame_start_tgl_o,   // toggles at frame start
    output reg                  frame_done_tgl_o,    // toggles at frame end
    output reg                  busy_o,              // level: capturing
    output reg  [PIXCNT_W-1:0]  last_pix_o           // pixels of last frame
);

    localparam PIX_W = (FMT == 2) ? 16 : 8;
    localparam PPW   = 32 / PIX_W;                   // pixels per word
    localparam [1:0] PPW_M1 = (FMT == 2) ? 2'd1 : 2'd3;   // PPW-1: 2 pixels (RAW16) or 4 pixels (8-bit) per word
    localparam BLK   = (VSYNC_BLANK_LEVEL != 0) ? 1'b1 : 1'b0;
    localparam HACT  = (HREF_ACTIVE_LEVEL != 0) ? 1'b1 : 1'b0;

    //--------------------------------------------------------------------------
    // Stage 0: input registers
    //--------------------------------------------------------------------------
    reg        vs_r, hs_r;
    reg [7:0]  d_r;

    always @(posedge pclk or negedge rst_n) begin
        if (!rst_n) begin
            vs_r <= BLK;
            hs_r <= 1'b0;
        end else begin
            vs_r <= vsync_i;
            hs_r <= (href_i == HACT);
        end
    end

    always @(posedge pclk) d_r <= data_i;

    //--------------------------------------------------------------------------
    // Frame boundaries (from stage 0)
    //--------------------------------------------------------------------------
    wire blank = (vs_r == BLK);
    reg  blank_q;

    wire fs = blank_q & ~blank;                      // blanking -> active
    wire fe = ~blank_q & blank;                      // active -> blanking

    //--------------------------------------------------------------------------
    // Control state
    //--------------------------------------------------------------------------
    reg run_q;                                       // frame being captured
    reg tail_q;                                      // frame end seen, no new bytes
    reg fe_q1;                                       // 1 cycle after frame end
    reg flush_q;                                     // pad the partial word
    reg fin_q;                                       // emit the last word

    // arm is decided at the frame-start edge; run_w lets a pixel that arrives in
    // the very same cycle (HREF rising together with VSYNC) be captured too
    wire arm    = fs & en_i & ~run_q;
    wire run_w  = run_q | arm;
    wire byte_v = hs_r & run_w & ~tail_q;

    //--------------------------------------------------------------------------
    // Byte -> pixel stage (registered)
    //--------------------------------------------------------------------------
    reg              phase_q;                        // byte phase inside a line
    reg              px_v_q;
    reg [PIX_W-1:0]  px_d_q;
    reg [7:0]        hi_q;

    always @(posedge pclk or negedge rst_n) begin
        if (!rst_n) begin
            phase_q <= 1'b0;
            px_v_q  <= 1'b0;
        end else begin
            px_v_q <= 1'b0;
            if (!hs_r)       phase_q <= 1'b0;
            else if (byte_v) phase_q <= ~phase_q;

            if (byte_v) begin
                case (FMT)
                    1:       px_v_q <= ~phase_q;     // even bytes = Y
                    2:       px_v_q <=  phase_q;     // second byte completes pixel
                    default: px_v_q <= 1'b1;
                endcase
            end
        end
    end

    always @(posedge pclk) begin
        if (byte_v) hi_q <= d_r;
    end

    generate
        if (FMT == 2) begin : g_px16
            always @(posedge pclk) px_d_q <= {hi_q, d_r};
        end else begin : g_px8
            always @(posedge pclk) px_d_q <= d_r;
        end
    endgenerate

    //--------------------------------------------------------------------------
    // Packer: shift in from the top, first pixel ends in the lowest lane.
    // During flush, zero pixels are shifted in until the word is complete.
    //--------------------------------------------------------------------------
    reg  [31:0]         sh_q;
    reg  [1:0]          cnt_q;                       // pixels already in sh_q
    reg  [PIXCNT_W-1:0] pix_cnt_q;

    wire                pad_v = flush_q & (cnt_q != 2'd0);
    wire                in_v  = px_v_q | pad_v;
    wire [PIX_W-1:0]    in_d  = pad_v ? {PIX_W{1'b0}} : px_d_q;
    wire [31:0]         pk_w  = {in_d, sh_q[31:PIX_W]};
    wire                pk_v  = in_v & (cnt_q == PPW_M1);

    //--------------------------------------------------------------------------
    // Hold stage: delays one word so the last word of a frame can be tagged
    //--------------------------------------------------------------------------
    reg  [31:0] hold_q;
    reg         hold_v_q;

    wire emit_mid = pk_v  & hold_v_q;                // push previous word
    wire emit_fin = fin_q & hold_v_q;                // push final word (last=1)
    wire emit     = emit_mid | emit_fin;

    // data registers (no reset)
    always @(posedge pclk) begin
        if (in_v)  sh_q      <= pk_w;
        if (pk_v)  hold_q    <= pk_w;
        if (emit)  wr_data_o <= hold_q;
    end

    // control registers
    always @(posedge pclk or negedge rst_n) begin
        if (!rst_n) begin
            blank_q           <= 1'b1;
            run_q             <= 1'b0;
            tail_q            <= 1'b0;
            fe_q1             <= 1'b0;
            flush_q           <= 1'b0;
            fin_q             <= 1'b0;
            cnt_q             <= 2'd0;
            pix_cnt_q         <= {PIXCNT_W{1'b0}};
            hold_v_q          <= 1'b0;
            wr_valid_o        <= 1'b0;
            wr_last_o         <= 1'b0;
            frame_start_tgl_o <= 1'b0;
            frame_done_tgl_o  <= 1'b0;
            busy_o            <= 1'b0;
            last_pix_o        <= {PIXCNT_W{1'b0}};
        end else begin
            blank_q    <= blank;
            wr_valid_o <= emit;
            wr_last_o  <= emit_fin;
            fe_q1      <= fe & run_q;

            // frame start: arm only when enabled
            if (arm) begin
                run_q             <= 1'b1;
                busy_o            <= 1'b1;
                cnt_q             <= 2'd0;
                pix_cnt_q         <= {PIXCNT_W{1'b0}};
                hold_v_q          <= 1'b0;
                frame_start_tgl_o <= ~frame_start_tgl_o;
            end

            // packer bookkeeping
            if (in_v)   cnt_q     <= pk_v ? 2'd0 : (cnt_q + 2'd1);
            if (px_v_q) pix_cnt_q <= pix_cnt_q + {{(PIXCNT_W-1){1'b0}}, 1'b1};
            if (pk_v)   hold_v_q  <= 1'b1;

            // frame end: stop taking bytes, flush, emit the last word
            if (fe && run_q)  tail_q <= 1'b1;
            if (fe_q1)        flush_q <= 1'b1;
            if (flush_q && (cnt_q == 2'd0)) begin
                flush_q <= 1'b0;
                fin_q   <= 1'b1;
            end
            if (fin_q) begin
                fin_q            <= 1'b0;
                run_q            <= 1'b0;
                tail_q           <= 1'b0;
                busy_o           <= 1'b0;
                hold_v_q         <= 1'b0;
                last_pix_o       <= pix_cnt_q;
                frame_done_tgl_o <= ~frame_done_tgl_o;
            end
        end
    end

endmodule
