//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_isp_top.v
//  Module      : tb_nexa_isp_top (+ isp_cam_src, a camera stream model)
//  Description : Self-checking testbench for nexa_isp_top. Two camera stream
//                models (cam0 = front, cam1 = down) feed the ISP, an APB master
//                programs it, a stream sink with random back-pressure collects
//                the output. Every frame is compared word by word with a
//                reference model written from the ISP specification:
//                  grey   : Y8 pass-through, RGB565 Y = (77R+150G+29B+128)>>8
//                  scale  : box average (sum*RECIP + 32768) >> 16, clamp 255,
//                           RECIP = round(65536 / (SX*SY))
//                  pack   : 4 pixels per word, first pixel in bits [7:0],
//                           padding with zeros, optional pixel XOR 0x80,
//                           tlast on the last word
//  Clock/Reset : 100 MHz clock, active-low reset
//  Version     : 1.0
//  Tests       : T0 register reset values and access errors
//                D1..D8 directed frames (formats, crop, scale 1..16, SEL,
//                       signed output, W_OUT = 1, width not multiple of 4,
//                       three frames with one configuration)
//                E1 bad window -> CFG_ERR and IRQ, no output
//                E2 camera frame shorter than the window -> SHORT, tlast seen
//                R  N_RANDOM random configurations, random camera gaps and
//                   random output back-pressure
//  Notes       : Prints "TB RESULT: PASS" or "TB RESULT: FAIL (n errors)".
//------------------------------------------------------------------------------
`timescale 1ns/1ps

//------------------------------------------------------------------------------
// Camera stream model: sends one frame of npix pixels as 32-bit words
//   fmt 0 : Y8      4 pixels per word, first pixel in bits [7:0]
//   fmt 1 : RGB565  2 pixels per word, first pixel in bits [15:0]
// The pixels are written by the testbench into pix[] (hierarchical access).
//------------------------------------------------------------------------------
module isp_cam_src (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start_i,
    input  wire [15:0] npix_i,
    input  wire        fmt_i,
    input  wire [3:0]  gap_i,
    output reg  [31:0] tdata_o,
    output reg         tvalid_o,
    input  wire        tready_i,
    output reg         tlast_o,
    output wire        busy_o
);

    reg [15:0] pix [0:4095];

    localparam [1:0] S_IDLE = 2'd0, S_SEND = 2'd1, S_GAP = 2'd2;
    reg [1:0] st;
    integer   widx, nw, ppw, gcnt;

    assign busy_o = (st != S_IDLE);

    function [31:0] build_word;
        input integer wi;
        input integer ppw_f;
        input integer npix_f;
        integer j, idx;
        reg [31:0] r;
        reg [15:0] p;
        begin
            r = 32'd0;
            for (j = 0; j < ppw_f; j = j + 1) begin
                idx = wi * ppw_f + j;
                if (idx < npix_f) begin
                    p = pix[idx];
                    if (ppw_f == 4) r = r | ({24'd0, p[7:0]} << (8 * j));
                    else            r = r | ({16'd0, p}      << (16 * j));
                end
            end
            build_word = r;
        end
    endfunction

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st       <= S_IDLE;
            tvalid_o <= 1'b0;
            tlast_o  <= 1'b0;
            tdata_o  <= 32'd0;
        end else begin
            case (st)
                S_IDLE: begin
                    if (start_i) begin
                        ppw  = fmt_i ? 2 : 4;
                        nw   = (npix_i + ppw - 1) / ppw;
                        widx = 0;
                        tdata_o  <= build_word(0, ppw, npix_i);
                        tvalid_o <= 1'b1;
                        tlast_o  <= (nw == 1);
                        st       <= S_SEND;
                    end
                end
                S_SEND: begin
                    if (tvalid_o && tready_i) begin
                        if (widx == nw - 1) begin
                            tvalid_o <= 1'b0;
                            tlast_o  <= 1'b0;
                            st       <= S_IDLE;
                        end else begin
                            widx = widx + 1;
                            if (gap_i == 4'd0) begin
                                tdata_o <= build_word(widx, ppw, npix_i);
                                tlast_o <= (widx == nw - 1);
                            end else begin
                                tvalid_o <= 1'b0;
                                tlast_o  <= 1'b0;
                                gcnt     = gap_i;
                                st       <= S_GAP;
                            end
                        end
                    end
                end
                S_GAP: begin
                    gcnt = gcnt - 1;
                    if (gcnt <= 0) begin
                        tdata_o  <= build_word(widx, ppw, npix_i);
                        tvalid_o <= 1'b1;
                        tlast_o  <= (widx == nw - 1);
                        st       <= S_SEND;
                    end
                end
                default: st <= S_IDLE;
            endcase
        end
    end

endmodule

//------------------------------------------------------------------------------
// Testbench
//------------------------------------------------------------------------------
module tb_nexa_isp_top;

    parameter LB_AW    = 7;
    parameter FIFO_AW  = 3;
    parameter N_RANDOM = 40;
    parameter TIMEOUT  = 300000;          // clocks to wait for one frame

    localparam [7:0]  INFO_AW = LB_AW;
    localparam [11:0] R_CTRL = 12'h000, R_STATUS = 12'h004, R_INDIM = 12'h008,
                      R_CROP = 12'h00C, R_OUTDIM = 12'h010, R_SCALE = 12'h014,
                      R_FRAMES = 12'h018, R_INFO = 12'h01C;

    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    // ---------------- APB ----------------
    reg         psel = 1'b0, penable = 1'b0, pwrite = 1'b0;
    reg  [11:0] paddr = 12'd0;
    reg  [31:0] pwdata = 32'd0;
    reg  [3:0]  pstrb = 4'd0;
    wire [31:0] prdata;
    wire        pready, pslverr;

    // ---------------- camera models ----------------
    wire [31:0] s0_tdata, s1_tdata;
    wire        s0_tvalid, s1_tvalid, s0_tready, s1_tready, s0_tlast, s1_tlast;
    wire        src0_busy, src1_busy;
    reg         start0 = 1'b0, start1 = 1'b0;
    reg  [15:0] npix = 16'd0;
    reg         cfmt = 1'b0;
    reg  [3:0]  gap0 = 4'd0, gap1 = 4'd0;

    isp_cam_src src0 (.clk(clk), .rst_n(rst_n), .start_i(start0), .npix_i(npix), .fmt_i(cfmt),
                      .gap_i(gap0), .tdata_o(s0_tdata), .tvalid_o(s0_tvalid),
                      .tready_i(s0_tready), .tlast_o(s0_tlast), .busy_o(src0_busy));
    isp_cam_src src1 (.clk(clk), .rst_n(rst_n), .start_i(start1), .npix_i(npix), .fmt_i(cfmt),
                      .gap_i(gap1), .tdata_o(s1_tdata), .tvalid_o(s1_tvalid),
                      .tready_i(s1_tready), .tlast_o(s1_tlast), .busy_o(src1_busy));

    // ---------------- DUT ----------------
    wire [31:0] m_tdata;
    wire        m_tvalid, m_tlast, irq;
    reg         m_tready = 1'b0;

    nexa_isp_top #(.LB_AW(LB_AW), .FIFO_AW(FIFO_AW)) dut (
        .clk(clk), .rst_n(rst_n),
        .psel(psel), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb), .prdata(prdata), .pready(pready), .pslverr(pslverr),
        .s0_tdata(s0_tdata), .s0_tvalid(s0_tvalid), .s0_tready(s0_tready), .s0_tlast(s0_tlast),
        .s1_tdata(s1_tdata), .s1_tvalid(s1_tvalid), .s1_tready(s1_tready), .s1_tlast(s1_tlast),
        .m_tdata(m_tdata), .m_tvalid(m_tvalid), .m_tready(m_tready), .m_tlast(m_tlast),
        .irq_o(irq)
    );

    // ---------------- bookkeeping ----------------
    integer errors = 0;
    integer seed   = 32'h0BADC0DE;

    task check(input cond, input [8*40:1] msg);
        begin
            if (!cond) begin
                errors = errors + 1;
                if (errors <= 25) $display("[%0t] CHECK FAILED: %0s", $time, msg);
            end
        end
    endtask

    function integer rnd;
        input integer n;
        begin
            rnd = ($random(seed) & 32'h7FFFFFFF) % n;
        end
    endfunction

    // ---------------- output sink with random back-pressure ----------------
    integer rdy_pct = 100;
    integer got_n = 0, last_cnt = 0, last_at = -1;
    reg [31:0] got_w [0:2047];

    always @(posedge clk) begin
        m_tready <= (rdy_pct >= 100) ? 1'b1 : (rnd(100) < rdy_pct);
        if (m_tvalid && m_tready) begin
            if (got_n < 2048) got_w[got_n] = m_tdata;
            if (m_tlast) begin
                last_cnt = last_cnt + 1;
                last_at  = got_n;
            end
            got_n = got_n + 1;
        end
    end

    // ---------------- APB master ----------------
    reg [31:0] apb_rd;
    reg        apb_er;

    task apb_write(input [11:0] addr, input [31:0] data);
        begin
            @(posedge clk); #1;
            psel = 1'b1; penable = 1'b0; pwrite = 1'b1; paddr = addr; pwdata = data; pstrb = 4'hF;
            @(posedge clk); #1;
            penable = 1'b1;
            @(posedge clk);
            apb_rd = prdata; apb_er = pslverr;
            #1;
            psel = 1'b0; penable = 1'b0; pwrite = 1'b0;
        end
    endtask

    task apb_read(input [11:0] addr);
        begin
            @(posedge clk); #1;
            psel = 1'b1; penable = 1'b0; pwrite = 1'b0; paddr = addr; pstrb = 4'hF;
            @(posedge clk); #1;
            penable = 1'b1;
            @(posedge clk);
            apb_rd = prdata; apb_er = pslverr;
            #1;
            psel = 1'b0; penable = 1'b0;
        end
    endtask

    // ---------------- reference model ----------------
    reg [7:0]  exp_p [0:4095];
    reg [31:0] exp_w [0:1023];
    integer    exp_np, exp_nw;

    function [7:0] gray_of;
        input [15:0] raw;
        input integer fmt;
        reg [7:0] r8, g8, b8;
        integer s;
        begin
            if (fmt == 0) begin
                gray_of = raw[7:0];
            end else begin
                r8 = {raw[15:11], raw[15:13]};
                g8 = {raw[10:5],  raw[10:9]};
                b8 = {raw[4:0],   raw[4:2]};
                s  = 77 * r8 + 150 * g8 + 29 * b8 + 128;
                gray_of = s >> 8;
            end
        end
    endfunction

    task fill_src(input integer cam, input integer fmt, input integer n);
        integer i;
        reg [15:0] v;
        begin
            for (i = 0; i < n; i = i + 1) begin
                v = $random(seed);
                if (fmt == 0) v = v & 16'h00FF;
                if (cam == 0) src0.pix[i] = v;
                else          src1.pix[i] = v;
            end
        end
    endtask

    task calc_expected(input integer cam, input integer fmt, input integer w_in,
                       input integer x0, input integer y0, input integer w_out,
                       input integer h_out, input integer sx, input integer sy,
                       input integer sgn);
        integer i, j, a, b, idx, n, recip, k, w, sum;
        reg [47:0] prod;
        reg [15:0] raw;
        reg [7:0]  g;
        reg [31:0] word;
        begin
            n      = sx * sy;
            recip  = (65536 + n / 2) / n;
            exp_np = w_out * h_out;
            for (j = 0; j < h_out; j = j + 1) begin
                for (i = 0; i < w_out; i = i + 1) begin
                    sum = 0;
                    for (b = 0; b < sy; b = b + 1) begin
                        for (a = 0; a < sx; a = a + 1) begin
                            idx = (y0 + j * sy + b) * w_in + x0 + i * sx + a;
                            raw = (cam == 0) ? src0.pix[idx] : src1.pix[idx];
                            sum = sum + gray_of(raw, fmt);
                        end
                    end
                    prod = sum;
                    prod = prod * recip + 32768;
                    if (prod[47:16] > 255) g = 8'd255;
                    else                   g = prod[23:16];
                    if (sgn != 0) g = g ^ 8'h80;
                    exp_p[j * w_out + i] = g;
                end
            end
            exp_nw = (exp_np + 3) / 4;
            for (w = 0; w < exp_nw; w = w + 1) begin
                word = 32'd0;
                for (k = 0; k < 4; k = k + 1)
                    if (w * 4 + k < exp_np) word = word | ({24'd0, exp_p[w * 4 + k]} << (8 * k));
                exp_w[w] = word;
            end
        end
    endtask

    // ---------------- ISP control helpers ----------------
    reg rdy_ok;

    task configure(input integer fmt, input integer sel, input integer sgn,
                   input integer w_in, input integer h_in, input integer x0, input integer y0,
                   input integer w_out, input integer h_out, input integer sx, input integer sy,
                   input integer irq_en);
        begin
            apb_write(R_CTRL,   32'd0);
            apb_write(R_INDIM,  (h_in  << 16) | w_in);
            apb_write(R_CROP,   (y0    << 16) | x0);
            apb_write(R_OUTDIM, (h_out << 16) | w_out);
            apb_write(R_SCALE,  (sy    << 8)  | sx);
            apb_write(R_CTRL,   32'd1 | (sel << 1) | (irq_en << 2) | (sgn << 3) | (fmt << 4));
        end
    endtask

    task wait_cfg_ready;
        integer c;
        begin
            rdy_ok = 1'b0;
            c = 0;
            while (!rdy_ok && c < 2000) begin
                apb_read(R_STATUS);
                if (apb_rd[4]) rdy_ok = 1'b1;
                c = c + 1;
            end
        end
    endtask

    task wait_sources_idle;
        integer c;
        begin
            c = 0;
            while ((src0_busy || src1_busy) && c < TIMEOUT) begin
                @(posedge clk);
                c = c + 1;
            end
            check(!(src0_busy || src1_busy), "camera model did not finish");
        end
    endtask

    // send one frame on both cameras (the unselected one must be drained)
    task send_frames(input integer fmt, input integer n_send, input integer ga, input integer gb);
        begin
            got_n = 0; last_cnt = 0; last_at = -1;
            npix = n_send;
            cfmt = fmt;
            gap0 = ga;
            gap1 = gb;
            @(posedge clk); #1;
            start0 = 1'b1; start1 = 1'b1;
            @(posedge clk); #1;
            start0 = 1'b0; start1 = 1'b0;
        end
    endtask

    task wait_done(output integer ok);
        integer c;
        begin
            ok = 0;
            c  = 0;
            while (!ok && c < TIMEOUT / 10) begin
                repeat (10) @(posedge clk);
                apb_read(R_STATUS);
                if (apb_rd[1]) ok = 1;
                c = c + 1;
            end
        end
    endtask

    // compare the collected output with the reference model
    task compare_output(input integer prefix_only);
        integer k, bad, c, n_cmp;
        begin
            c = 0;
            while (last_cnt == 0 && c < 20000) begin @(posedge clk); c = c + 1; end
            repeat (30) @(posedge clk);
            check(last_cnt == 1,            "exactly one tlast expected");
            check(last_at == got_n - 1,     "tlast must be on the last word");
            if (prefix_only) begin
                check(got_n >= 1, "at least one word expected");
                n_cmp = got_n - 1;
                if (n_cmp > exp_nw) n_cmp = exp_nw;
            end else begin
                check(got_n == exp_nw, "output word count");
                n_cmp = (got_n < exp_nw) ? got_n : exp_nw;
            end
            bad = 0;
            for (k = 0; k < n_cmp; k = k + 1) begin
                if (got_w[k] !== exp_w[k]) begin
                    bad = bad + 1;
                    if (bad <= 4)
                        $display("[%0t]   word %0d: got %08x expected %08x", $time, k, got_w[k], exp_w[k]);
                end
            end
            check(bad == 0, "output data differs from reference");
            if (bad == 0 && !prefix_only && got_n == exp_nw)
                $display("    ok: %0d words", got_n);
        end
    endtask

    // one complete test: configure, send frames, check data and status
    task run_case(input integer fmt, input integer sel, input integer sgn,
                  input integer w_in, input integer h_in, input integer x0, input integer y0,
                  input integer w_out, input integer h_out, input integer sx, input integer sy,
                  input integer ga, input integer gb, input integer rdy, input integer frames);
        integer f, okd, fr0;
        begin
            rdy_pct = rdy;
            configure(fmt, sel, sgn, w_in, h_in, x0, y0, w_out, h_out, sx, sy, 0);
            wait_cfg_ready;
            check(rdy_ok, "CFG_READY not reached");
            if (rdy_ok) begin
                apb_read(R_FRAMES);  fr0 = apb_rd[15:0];
                for (f = 0; f < frames; f = f + 1) begin
                    repeat (8) @(posedge clk);
                    fill_src(0, fmt, w_in * h_in);
                    fill_src(1, fmt, w_in * h_in);
                    calc_expected(sel, fmt, w_in, x0, y0, w_out, h_out, sx, sy, sgn);
                    send_frames(fmt, w_in * h_in, ga, gb);
                    wait_done(okd);
                    check(okd == 1, "DONE not set (timeout)");
                    compare_output(0);
                    wait_sources_idle;
                    apb_read(R_STATUS);
                    check(apb_rd[1] == 1'b1, "STATUS.DONE expected");
                    check(apb_rd[2] == 1'b0, "STATUS.CFG_ERR unexpected");
                    check(apb_rd[3] == 1'b0, "STATUS.SHORT unexpected");
                    apb_write(R_STATUS, 32'h2);
                    apb_read(R_STATUS);
                    check(apb_rd[1] == 1'b0, "DONE did not clear");
                end
                apb_read(R_FRAMES);
                check(apb_rd[15:0] == ((fr0 + frames) & 16'hFFFF), "FRAMES counter");
            end
            rdy_pct = 100;
        end
    endtask

    // ---------------- sequence ----------------
    integer i, okd, t;
    integer v_fmt, v_cam, v_sgn, v_win, v_hin, v_x0, v_y0, v_wout, v_hout, v_sx, v_sy, mw, mh;

    initial begin
        repeat (6) @(posedge clk);
        #1 rst_n = 1'b1;
        repeat (4) @(posedge clk);

        //----------------------------------------------------------------------
        $display("T0  register reset values and access errors");
        apb_read(R_CTRL);    check(apb_rd == 32'd0, "CTRL reset value");
        apb_read(R_STATUS);  check(apb_rd == 32'd0, "STATUS reset value");
        apb_read(R_FRAMES);  check(apb_rd == 32'd0, "FRAMES reset value");
        apb_read(R_INFO);    check(apb_rd == {16'd0, INFO_AW, 8'd1}, "INFO value");
        check(apb_er == 1'b0, "INFO read must not error");
        apb_write(R_INFO, 32'd5);    check(apb_er == 1'b1, "write to INFO must error");
        apb_write(R_FRAMES, 32'd5);  check(apb_er == 1'b1, "write to FRAMES must error");
        apb_read(12'h020);           check(apb_er == 1'b1, "read of unmapped address must error");
        apb_write(R_INDIM, 32'h00100020);
        apb_read(R_INDIM);           check(apb_rd == 32'h00100020, "IN_DIM read back");
        apb_write(R_INDIM, 32'd0);

        //----------------------------------------------------------------------
        $display("D1  Y8 cam0, 16x12 -> 8x6, scale 2x2");
        run_case(0, 0, 0, 16, 12, 0, 0, 8, 6, 2, 2, 0, 0, 100, 1);

        $display("D2  Y8 cam1 (down), 24x16, crop (4,2) -> 5x4, scale 3x3, gaps and stalls");
        run_case(0, 1, 0, 24, 16, 4, 2, 5, 4, 3, 3, 2, 1, 60, 1);

        $display("D3  RGB565 cam0, 20x10 -> 10x5, scale 2x2");
        run_case(1, 0, 0, 20, 10, 0, 0, 10, 5, 2, 2, 0, 0, 100, 1);

        $display("D4  signed output (INT8 for the NPU), Y8 cam1, 16x8 -> 4x2, scale 4x4");
        run_case(0, 1, 1, 16, 8, 0, 0, 4, 2, 4, 4, 0, 0, 100, 1);

        $display("D5  scale 1x1 (no averaging), 12x8 -> 12x8");
        run_case(0, 0, 0, 12, 8, 0, 0, 12, 8, 1, 1, 0, 0, 100, 1);

        $display("D6  W_OUT = 1 (line buffer forwarding), 8x10, crop (1,1) -> 1x4, scale 3x2");
        run_case(0, 0, 0, 8, 10, 1, 1, 1, 4, 3, 2, 0, 0, 100, 1);

        $display("D7  largest box 16x16, 32x32 -> 2x2");
        run_case(0, 1, 0, 32, 32, 0, 0, 2, 2, 16, 16, 0, 0, 100, 1);

        $display("D8  width not a multiple of 4 (13x7 -> 4x3, scale 3x2), three frames");
        run_case(0, 0, 0, 13, 7, 0, 0, 4, 3, 3, 2, 1, 1, 80, 3);

        //----------------------------------------------------------------------
        $display("E1  window larger than the camera frame -> CFG_ERR and IRQ, no output");
        got_n = 0;
        configure(0, 0, 0, 16, 12, 10, 0, 4, 4, 2, 2, 1);          // X0 + 4*2 = 18 > 16, IRQ_EN
        repeat (300) @(posedge clk);
        apb_read(R_STATUS);
        check(apb_rd[2] == 1'b1, "CFG_ERR expected");
        check(apb_rd[4] == 1'b0, "CFG_READY must be 0 for a bad window");
        check(irq == 1'b1,       "IRQ expected on CFG_ERR");
        check(got_n == 0,        "no output expected");
        apb_write(R_CTRL, 32'd0);
        apb_write(R_STATUS, 32'h4);
        repeat (4) @(posedge clk);
        apb_read(R_STATUS);
        check(apb_rd[2] == 1'b0, "CFG_ERR did not clear");
        check(irq == 1'b0,       "IRQ must drop");

        //----------------------------------------------------------------------
        $display("E2  camera frame shorter than the window -> SHORT and a tlast");
        rdy_pct = 100;
        configure(0, 0, 0, 16, 12, 0, 0, 8, 6, 2, 2, 0);
        wait_cfg_ready;
        check(rdy_ok, "CFG_READY not reached");
        repeat (8) @(posedge clk);
        fill_src(0, 0, 16 * 12);
        fill_src(1, 0, 16 * 12);
        calc_expected(0, 0, 16, 0, 0, 8, 6, 2, 2, 0);
        send_frames(0, 16 * 6, 0, 0);                              // only 6 of 12 rows
        wait_done(okd);
        check(okd == 1, "DONE not set for a short frame");
        compare_output(1);
        wait_sources_idle;
        apb_read(R_STATUS);
        check(apb_rd[3] == 1'b1, "SHORT expected");
        apb_write(R_STATUS, 32'hA);

        //----------------------------------------------------------------------
        $display("R   %0d random configurations", N_RANDOM);
        for (t = 0; t < N_RANDOM; t = t + 1) begin
            v_fmt = rnd(2);
            v_cam = rnd(2);
            v_sgn = rnd(2);
            v_sx  = 1 + rnd(4);
            v_sy  = 1 + rnd(4);
            v_x0  = rnd(4);
            v_y0  = rnd(4);
            v_win = v_x0 + v_sx * (1 + rnd(10)) + rnd(5);
            v_hin = v_y0 + v_sy * (1 + rnd(8))  + rnd(4);
            mw    = (v_win - v_x0) / v_sx;   if (mw > 16) mw = 16;
            mh    = (v_hin - v_y0) / v_sy;   if (mh > 12) mh = 12;
            v_wout = 1 + rnd(mw);
            v_hout = 1 + rnd(mh);
            $display("  #%0d fmt=%0d cam=%0d sgn=%0d in=%0dx%0d crop=(%0d,%0d) out=%0dx%0d box=%0dx%0d",
                     t, v_fmt, v_cam, v_sgn, v_win, v_hin, v_x0, v_y0, v_wout, v_hout, v_sx, v_sy);
            run_case(v_fmt, v_cam, v_sgn, v_win, v_hin, v_x0, v_y0, v_wout, v_hout, v_sx, v_sy,
                     rnd(5), rnd(5), 30 + rnd(71), 1);
        end

        //----------------------------------------------------------------------
        repeat (20) @(posedge clk);
        if (errors == 0) $display("TB RESULT: PASS");
        else             $display("TB RESULT: FAIL (%0d errors)", errors);
        $finish;
    end

    initial begin
        repeat (40000000) @(posedge clk);
        $display("TB RESULT: FAIL (global timeout)");
        $finish;
    end

endmodule
