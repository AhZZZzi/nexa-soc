//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_isp_top.v
//  Module      : nexa_isp_top
//  Description : Image signal processor between the cameras and the DMA.
//                Takes the pixel streams of two camera interfaces (front and
//                down), selects one of them frame by frame, converts to grey,
//                crops, downscales by box averaging and delivers a small grey
//                frame (4 pixels per 32-bit word, tlast on the last word) to
//                the DMA stream input.
//                    cam0 --\                     grey     box      pack
//                            >-- select -- unpack -- gray -- scale -- pack -- FIFO -- DMA
//                    cam1 --/
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Registers   : APB slave, word offsets
//                0x00 CTRL     [0] EN   [1] SEL (0 = cam0, 1 = cam1)   [2] IRQ_EN
//                              [3] OUT_SIGNED (output = grey - 128, INT8 for the NPU)
//                              [4] FMT (0 = Y8 words, 1 = RGB565 words)
//                0x04 STATUS   [0] BUSY (RO)  [1] DONE (W1C)  [2] CFG_ERR (W1C)
//                              [3] SHORT (W1C)  [4] CFG_READY (RO)
//                0x08 IN_DIM   [11:0] W_IN  [27:16] H_IN     (camera frame size, pixels)
//                0x0C CROP     [11:0] X0    [27:16] Y0       (top-left of the window)
//                0x10 OUT_DIM  [8:0]  W_OUT [27:16] H_OUT    (output size, W_OUT <= 2**LB_AW)
//                0x14 SCALE    [4:0]  SX    [12:8]  SY       (box size 1..16, input pixels
//                                                             per output pixel)
//                0x18 FRAMES   completed frames (RO, 16 bit)
//                0x1C INFO     [7:0] version  [15:8] LB_AW (RO)
//                IN_DIM / CROP / OUT_DIM / SCALE are locked while a frame is in
//                progress. Output pixel (i, j) = average of the SX x SY box at
//                (X0 + i*SX, Y0 + j*SY). The window must fit the camera frame
//                (X0 + W_OUT*SX <= W_IN, Y0 + H_OUT*SY <= H_IN), otherwise
//                CFG_ERR is set and no frame is produced.
//  Frame flow  : after EN, a setup sequence (about 70 clocks, after every config
//                write) computes the window ends and the box reciprocal. Then
//                the ISP waits for the START of a frame on the selected input,
//                processes it, and ends the output with tlast. Frames of the
//                unselected input are drained (discarded) so that camera FIFOs
//                never fill up. A change of SEL takes effect at the next frame
//                start; the new input is only used from the beginning of one of
//                its frames.
//  Notes       : - The cameras cannot be stalled: the ISP accepts one input word
//                  every 2..4 clocks, much faster than a sensor delivers it, and
//                  only slows down while the output FIFO is nearly full (credit
//                  based, so the FIFO can never overflow).
//                - SHORT is set when the camera frame ended before the window
//                  was complete; the output is then terminated with whatever
//                  was produced (or one zero word), so the DMA always sees a
//                  tlast.
//                - The stream interface is the same as the camera interface
//                  output: {tdata, tvalid, tready, tlast}.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_isp_top #(
    parameter LB_AW   = 7,                      // max output width = 2**LB_AW
    parameter FIFO_AW = 3                       // output FIFO = 2**FIFO_AW words
) (
    input  wire         clk,
    input  wire         rst_n,

    // ---------------- APB register slave ----------------
    input  wire         psel,
    input  wire         penable,
    input  wire         pwrite,
    input  wire [11:0]  paddr,
    input  wire [31:0]  pwdata,
    input  wire [3:0]   pstrb,
    output wire [31:0]  prdata,
    output wire         pready,
    output wire         pslverr,

    // ---------------- camera streams ----------------
    input  wire [31:0]  s0_tdata,
    input  wire         s0_tvalid,
    output wire         s0_tready,
    input  wire         s0_tlast,

    input  wire [31:0]  s1_tdata,
    input  wire         s1_tvalid,
    output wire         s1_tready,
    input  wire         s1_tlast,

    // ---------------- output stream (to the DMA) ----------------
    output wire [31:0]  m_tdata,
    output wire         m_tvalid,
    input  wire         m_tready,
    output wire         m_tlast,

    output wire         irq_o
);

    localparam FIFO_DEPTH = 1 << FIFO_AW;
    localparam [7:0] INFO_AW = LB_AW;

    localparam [11:0] A_CTRL = 12'd0, A_STATUS = 12'd1, A_INDIM = 12'd2, A_CROP = 12'd3,
                      A_OUTDIM = 12'd4, A_SCALE = 12'd5, A_FRAMES = 12'd6, A_INFO = 12'd7;

    localparam [2:0] M_OFF = 3'd0, M_IDLE = 3'd1, M_FRAME = 3'd2, M_END = 3'd3,
                     M_FLUSH = 3'd4, M_DONE = 3'd5;

    //==========================================================================
    // register interface
    //==========================================================================
    wire        reg_wr, reg_rd, reg_pwrite;
    wire [11:0] reg_addr;
    wire [31:0] reg_wdata;
    wire [3:0]  reg_wstrb;
    reg  [31:0] reg_rdata;
    reg         reg_err;

    nexa_apb_regif #(.ADDR_W(12), .DATA_W(32)) u_apb (
        .clk(clk), .rst_n(rst_n),
        .psel(psel), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb), .prdata(prdata), .pready(pready), .pslverr(pslverr),
        .reg_wr(reg_wr), .reg_rd(reg_rd), .reg_pwrite(reg_pwrite), .reg_addr(reg_addr),
        .reg_wdata(reg_wdata), .reg_wstrb(reg_wstrb), .reg_rdata(reg_rdata), .reg_err(reg_err)
    );

    wire [9:0] widx = reg_addr[11:2];

    function [31:0] merge;
        input [31:0] old;
        input [31:0] nw;
        input [3:0]  st;
        begin
            merge = { st[3] ? nw[31:24] : old[31:24],
                      st[2] ? nw[23:16] : old[23:16],
                      st[1] ? nw[15:8]  : old[15:8],
                      st[0] ? nw[7:0]   : old[7:0] };
        end
    endfunction

    //==========================================================================
    // registers and main state
    //==========================================================================
    reg [2:0]   m_q;
    reg         en_q, sel_q, irq_en_q, osign_q, fmt_q;
    reg [31:0]  indim_q, crop_q, outdim_q, scale_q;
    reg         done_q, cfgerr_q, short_q;
    reg [15:0]  frames_q;
    reg         cur_q;                                  // input of the frame in progress
    reg [1:0]   mid_q;                                  // input k is inside a frame

    wire [11:0] w_in   = indim_q[11:0];
    wire [11:0] h_in   = indim_q[27:16];
    wire [11:0] x0     = crop_q[11:0];
    wire [11:0] y0     = crop_q[27:16];
    wire [LB_AW:0] w_out = outdim_q[LB_AW:0];
    wire [11:0] h_out  = outdim_q[27:16];
    wire [4:0]  sx     = scale_q[4:0];
    wire [4:0]  sy     = scale_q[12:8];

    wire busy = (m_q == M_FRAME) | (m_q == M_END) | (m_q == M_FLUSH) | (m_q == M_DONE);

    //==========================================================================
    // setup sequence: window ends and reciprocal (shared multiplier / divider)
    //==========================================================================
    localparam [1:0] SU_IDLE = 2'd0, SU_START = 2'd1, SU_WAIT = 2'd2, SU_FIN = 2'd3;

    reg  [1:0]  su_q;
    reg  [1:0]  step_q;
    reg         dirty_q, ready_q, ok_q;
    reg  [11:0] xspan_q;
    reg  [15:0] yspan_q;
    reg  [8:0]  n_q;
    reg  [16:0] recip_q;
    reg  [11:0] x_end_q, y_end_q;

    reg  [15:0] mul_a, mul_b;
    wire        mul_busy, mul_done;
    wire [31:0] mul_p;
    wire        div_busy, div_done;
    wire [16:0] div_q;

    always @* begin
        case (step_q)
            2'd0:    begin mul_a = {{(16-(LB_AW+1)){1'b0}}, w_out}; mul_b = {11'd0, sx}; end
            2'd1:    begin mul_a = {4'd0, h_out}; mul_b = {11'd0, sy}; end
            default: begin mul_a = {11'd0, sx};   mul_b = {11'd0, sy}; end
        endcase
    end

    nexa_seq_mul #(.A_W(16), .B_W(16)) u_mul (
        .clk(clk), .rst_n(rst_n),
        .start_i((su_q == SU_START) && (step_q != 2'd3)), .a_i(mul_a), .b_i(mul_b),
        .busy_o(mul_busy), .done_o(mul_done), .p_o(mul_p)
    );

    wire [8:0] div_den = (n_q == 9'd0) ? 9'd1 : n_q;

    nexa_seq_div #(.N_W(17), .D_W(9)) u_div (
        .clk(clk), .rst_n(rst_n),
        .start_i((su_q == SU_START) && (step_q == 2'd3)),
        .num_i(17'd65536 + {9'd0, n_q[8:1]}), .den_i(div_den),
        .busy_o(div_busy), .done_o(div_done), .quo_o(div_q)
    );

    wire [16:0] x_end_w = {5'd0, x0} + {5'd0, xspan_q};
    wire [16:0] y_end_w = {5'd0, y0} + {1'd0, yspan_q};
    wire ok_w = (sx != 5'd0) && (sx <= 5'd16) && (sy != 5'd0) && (sy <= 5'd16) &&
                (w_out != {(LB_AW+1){1'b0}}) && (w_out <= (1 << LB_AW)) && (h_out != 12'd0) &&
                (w_in != 12'd0) && (h_in != 12'd0) &&
                (x_end_w <= {5'd0, w_in}) && (y_end_w <= {5'd0, h_in});

    //==========================================================================
    // datapath wires
    //==========================================================================
    wire         fs;                                    // frame start pulse
    wire         unp_ready;
    wire         unp_v, unp_eow, unp_eof;
    wire [15:0]  unp_d;
    wire         g_v, g_eow, g_eof;
    wire [7:0]   g_d;
    wire         sc_v, sc_last, sc_wd;
    wire [7:0]   sc_d;
    wire         pk_we;
    wire [32:0]  pk_d;
    wire         flush;
    wire [FIFO_AW:0] fifo_count;

    // ---- credits: words accepted whose output has not reached the FIFO yet ----
    reg  [4:0]   inflight_q;
    reg  [2:0]   wd_dly_q;
    wire         wd_rel = wd_dly_q[2];
    wire         can_accept = ({1'b0, fifo_count} + {inflight_q, 1'b0} + 6'd2) <= FIFO_DEPTH;

    // ---- input select / drain ----
    wire         act       = (m_q == M_IDLE) ? sel_q : cur_q;
    wire         act_valid = act ? s1_tvalid : s0_tvalid;
    wire         act_last  = act ? s1_tlast  : s0_tlast;
    wire [31:0]  act_data  = act ? s1_tdata  : s0_tdata;
    wire         act_mid   = act ? mid_q[1]  : mid_q[0];
    wire         proc_ok   = ((m_q == M_FRAME) | ((m_q == M_IDLE) & ~act_mid)) & can_accept & unp_ready;
    wire         proc_take = proc_ok & act_valid;

    wire         ending    = (m_q == M_END) | (m_q == M_FLUSH) | (m_q == M_DONE);

    assign s0_tready = (m_q == M_OFF) |
                       ((m_q == M_IDLE)  & ((sel_q != 1'b0) | mid_q[0] | proc_ok)) |
                       ((m_q == M_FRAME) & ((cur_q != 1'b0) | proc_ok)) |
                       (ending & (cur_q != 1'b0));
    assign s1_tready = (m_q == M_OFF) |
                       ((m_q == M_IDLE)  & ((sel_q != 1'b1) | mid_q[1] | proc_ok)) |
                       ((m_q == M_FRAME) & ((cur_q != 1'b1) | proc_ok)) |
                       (ending & (cur_q != 1'b1));

    assign fs = (m_q == M_IDLE) & proc_take;

    wire run_ok = en_q & ready_q & ok_q;

    //==========================================================================
    // pipeline
    //==========================================================================
    nexa_isp_unpack u_unp (
        .clk(clk), .rst_n(rst_n), .fmt_i(fmt_q),
        .in_valid_i(proc_take), .in_data_i(act_data), .in_last_i(act_last), .ready_o(unp_ready),
        .px_valid_o(unp_v), .px_data_o(unp_d), .px_eow_o(unp_eow), .px_eof_o(unp_eof)
    );

    nexa_isp_gray u_gray (
        .clk(clk), .rst_n(rst_n), .fmt_i(fmt_q),
        .px_valid_i(unp_v), .px_data_i(unp_d), .px_eow_i(unp_eow), .px_eof_i(unp_eof),
        .g_valid_o(g_v), .g_data_o(g_d), .g_eow_o(g_eow), .g_eof_o(g_eof)
    );

    nexa_isp_scale #(.LB_AW(LB_AW)) u_scale (
        .clk(clk), .rst_n(rst_n), .start_i(fs),
        .w_in_i(w_in), .x0_i(x0), .x_end_i(x_end_q), .y0_i(y0), .y_end_i(y_end_q),
        .sx_i(sx), .sy_i(sy), .w_out_i(w_out), .h_out_i(h_out), .recip_i(recip_q),
        .in_valid_i(g_v), .in_data_i(g_d), .in_eow_i(g_eow),
        .out_valid_o(sc_v), .out_data_o(sc_d), .out_last_o(sc_last), .wd_o(sc_wd)
    );

    nexa_isp_pack u_pack (
        .clk(clk), .rst_n(rst_n), .clr_i(fs), .signed_i(osign_q),
        .pv_i(sc_v), .pd_i(sc_d), .plast_i(sc_last), .flush_i(flush),
        .wr_en_o(pk_we), .wr_data_o(pk_d)
    );

    wire [32:0] fifo_rd;
    nexa_sync_fifo #(.DATA_W(33), .ADDR_W(FIFO_AW)) u_fifo (
        .clk(clk), .rst_n(rst_n),
        .wr_en_i(pk_we), .wr_data_i(pk_d),
        .rd_valid_o(m_tvalid), .rd_ready_i(m_tready), .rd_data_o(fifo_rd),
        .count_o(fifo_count)
    );

    assign m_tdata = fifo_rd[31:0];
    assign m_tlast = fifo_rd[32];

    //==========================================================================
    // control
    //==========================================================================
    reg emitted_q;
    assign flush = (m_q == M_FLUSH) & (fifo_count < FIFO_DEPTH);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            m_q        <= M_OFF;
            en_q       <= 1'b0;  sel_q <= 1'b0;  irq_en_q <= 1'b0;
            osign_q    <= 1'b0;  fmt_q <= 1'b0;
            indim_q    <= 32'd0; crop_q <= 32'd0; outdim_q <= 32'd0; scale_q <= 32'd0;
            done_q     <= 1'b0;  cfgerr_q <= 1'b0; short_q <= 1'b0;
            frames_q   <= 16'd0;
            cur_q      <= 1'b0;
            mid_q      <= 2'b00;
            inflight_q <= 5'd0;
            wd_dly_q   <= 3'd0;
            emitted_q  <= 1'b0;
            su_q       <= SU_IDLE;
            step_q     <= 2'd0;
            dirty_q    <= 1'b1;
            ready_q    <= 1'b0;
            ok_q       <= 1'b0;
        end else begin
            // ---------------- register writes ----------------
            if (reg_wr) begin
                case (widx)
                    A_CTRL: if (reg_wstrb[0]) begin
                        en_q     <= reg_wdata[0];
                        sel_q    <= reg_wdata[1];
                        irq_en_q <= reg_wdata[2];
                        osign_q  <= reg_wdata[3];
                        fmt_q    <= reg_wdata[4];
                    end
                    A_STATUS: if (reg_wstrb[0]) begin
                        if (reg_wdata[1]) done_q   <= 1'b0;
                        if (reg_wdata[2]) cfgerr_q <= 1'b0;
                        if (reg_wdata[3]) short_q  <= 1'b0;
                    end
                    A_INDIM:  if (!busy) begin indim_q  <= merge(indim_q,  reg_wdata, reg_wstrb); dirty_q <= 1'b1; ready_q <= 1'b0; end
                    A_CROP:   if (!busy) begin crop_q   <= merge(crop_q,   reg_wdata, reg_wstrb); dirty_q <= 1'b1; ready_q <= 1'b0; end
                    A_OUTDIM: if (!busy) begin outdim_q <= merge(outdim_q, reg_wdata, reg_wstrb); dirty_q <= 1'b1; ready_q <= 1'b0; end
                    A_SCALE:  if (!busy) begin scale_q  <= merge(scale_q,  reg_wdata, reg_wstrb); dirty_q <= 1'b1; ready_q <= 1'b0; end
                    default: ;
                endcase
            end

            // ---------------- setup sequence ----------------
            case (su_q)
                SU_IDLE: begin
                    if (dirty_q && !busy) begin
                        dirty_q <= 1'b0;
                        step_q  <= 2'd0;
                        su_q    <= SU_START;
                    end
                end
                SU_START: su_q <= SU_WAIT;
                SU_WAIT: begin
                    if (step_q != 2'd3 ? mul_done : div_done) begin
                        case (step_q)
                            2'd0: xspan_q <= mul_p[11:0];
                            2'd1: yspan_q <= mul_p[15:0];
                            2'd2: n_q     <= mul_p[8:0];
                            default: recip_q <= div_q;
                        endcase
                        if (step_q == 2'd3) su_q <= SU_FIN;
                        else begin step_q <= step_q + 2'd1; su_q <= SU_START; end
                    end
                end
                SU_FIN: begin
                    x_end_q <= x_end_w[11:0];
                    y_end_q <= y_end_w[11:0];
                    ok_q    <= ok_w;
                    ready_q <= ~dirty_q;
                    su_q    <= SU_IDLE;
                end
            endcase

            // ---------------- input bookkeeping ----------------
            if (s0_tvalid && s0_tready) mid_q[0] <= ~s0_tlast;
            if (s1_tvalid && s1_tready) mid_q[1] <= ~s1_tlast;

            // ---------------- credits ----------------
            wd_dly_q   <= {wd_dly_q[1:0], sc_wd};
            inflight_q <= inflight_q + {4'd0, proc_take} - {4'd0, wd_rel};
            if (fs)                    emitted_q <= 1'b0;
            else if (sc_v && sc_last)  emitted_q <= 1'b1;

            // ---------------- frame control ----------------
            case (m_q)
                M_OFF: begin
                    if (run_ok) m_q <= M_IDLE;
                    else if (en_q && ready_q && !ok_q) cfgerr_q <= 1'b1;   // enabled with a bad window
                end
                M_IDLE: begin
                    if (!run_ok) m_q <= M_OFF;
                    else if (proc_take) begin
                        cur_q <= sel_q;
                        m_q   <= act_last ? M_END : M_FRAME;
                    end
                end
                M_FRAME: begin
                    if (proc_take && act_last) m_q <= M_END;
                end
                M_END: begin
                    if (inflight_q == 5'd0)
                        m_q <= emitted_q ? M_DONE : M_FLUSH;
                end
                M_FLUSH: begin
                    if (flush) m_q <= M_DONE;
                end
                M_DONE: begin
                    done_q   <= 1'b1;
                    frames_q <= frames_q + 16'd1;
                    if (!emitted_q) short_q <= 1'b1;
                    m_q      <= run_ok ? M_IDLE : M_OFF;
                end
                default: m_q <= M_OFF;
            endcase
        end
    end

    //==========================================================================
    // register read
    //==========================================================================
    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;
        case (widx)
            A_CTRL:   reg_rdata = {27'd0, fmt_q, osign_q, irq_en_q, sel_q, en_q};
            A_STATUS: reg_rdata = {27'd0, ready_q & ok_q, short_q, cfgerr_q, done_q, busy};
            A_INDIM:  reg_rdata = indim_q;
            A_CROP:   reg_rdata = crop_q;
            A_OUTDIM: reg_rdata = outdim_q;
            A_SCALE:  reg_rdata = scale_q;
            A_FRAMES: begin reg_rdata = {16'd0, frames_q}; reg_err = reg_pwrite; end
            A_INFO:   begin reg_rdata = {16'd0, INFO_AW, 8'd1}; reg_err = reg_pwrite; end
            default:  reg_err = 1'b1;
        endcase
    end

    assign irq_o = irq_en_q & (done_q | cfgerr_q | short_q);

endmodule
