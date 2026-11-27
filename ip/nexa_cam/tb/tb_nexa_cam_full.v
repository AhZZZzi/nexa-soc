//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_cam_full.v
//  Module      : tb_nexa_cam_full
//  Description : Thorough self-checking testbench for nexa_cam_if. A behavioral
//                DVP camera (any frame size, RAW8 / YUYV / RGB565 byte order,
//                both VSYNC and HREF polarities, random VSYNC-to-HREF lead and
//                line gaps) feeds the DUT; every captured word is compared with
//                a reference packing model built from the pixels the camera
//                actually sent. The register port is driven by AXI4 single-beat
//                tasks with optional response delays.
//  Clock/Reset : clk and pclk are asynchronous (defaults 50 MHz / 25 MHz with a
//                phase offset), active-low reset
//  Version     : 1.2
//  Notes       : - Override on the vsim line, e.g.
//                    -gFMT=1 -gVSYNC_BLANK_LEVEL=0 -gHREF_ACTIVE_LEVEL=0
//                    -gCLK_HALF=10 -gPCLK_HALF=5
//                - The RTL does not reset its data registers (wr_data_o, the FIFO
//                  memory and read register), so they are X until first written.
//                  CLEAN_X=1 (default) zeroes them at time 0 so the waveform has
//                  no red lines; the data is still checked whenever it is valid
//                  (a compare against the reference, plus an explicit X check on
//                  str_tdata / str_tlast while str_tvalid = 1). -gCLEAN_X=0
//                  leaves them as the RTL does.
//                - FMT: 0 RAW8, 1 Y from YUYV (chroma bytes are random junk),
//                  2 RAW16 (first byte = high byte). 4 x 8-bit or 2 x 16-bit
//                  pixels per word, first pixel in the lowest lane, partial last
//                  word zero padded.
//                - Tests: C1 reset values, C2 CSR access and error responses,
//                  C3 no capture while EN = 0, C4 single shot + CPU pop,
//                  C5 EN set mid-frame (captured only from the next frame),
//                  C6 SIZE_ERR and W1C rules, C7 IRQ gating, C8 continuous
//                  stream mode with random back-pressure, C9 stalled stream +
//                  DATA read in stream mode, C10 FIFO overflow and recovery,
//                  C11 reset in the middle of a capture, C12 random frames.
//                - DUMP=1 writes cam_sent.txt (every byte the camera sent, per
//                  frame) and cam_rx.txt (every word the receiver produced) so
//                  an independent script (sim/run_regression.py) can re-check
//                  the packing with its own model.
//                - Prints "TB RESULT: PASS" or "TB RESULT: FAIL".
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_cam_full;

    parameter FMT               = 0;
    parameter VSYNC_BLANK_LEVEL = 1;
    parameter HREF_ACTIVE_LEVEL = 1;
    parameter FIFO_ADDR_W       = 6;
    parameter CLK_HALF          = 10;          // clk  50 MHz
    parameter PCLK_HALF         = 20;          // pclk 25 MHz
    parameter PCLK_PHASE        = 7;           // pclk offset in ns
    parameter NUM_RANDOM        = 14;
    parameter DUMP              = 0;           // 1 = write cam_sent.txt / cam_rx.txt
    parameter CLEAN_X           = 1;           // 1 = zero the unreset data registers at time 0
    parameter TIMEOUT_NS        = 60000000;

    localparam PIX_W      = (FMT == 2) ? 16 : 8;
    localparam PPW        = 32 / PIX_W;                    // pixels per word
    localparam BPP        = (FMT == 0) ? 1 : 2;            // bytes per pixel on the wire
    localparam FIFO_DEPTH = 1 << FIFO_ADDR_W;
    localparam DEF_W      = 10;
    localparam DEF_H_MAX  = (FIFO_DEPTH * PPW) / DEF_W;     // default frame must fit the FIFO
    localparam DEF_H      = (DEF_H_MAX < 7) ? ((DEF_H_MAX < 1) ? 1 : DEF_H_MAX) : 7;
    localparam [0:0] BLK  = (VSYNC_BLANK_LEVEL != 0) ? 1'b1 : 1'b0;
    localparam [0:0] HACT = (HREF_ACTIVE_LEVEL != 0) ? 1'b1 : 1'b0;

    localparam [31:0] R_CTRL = 32'h00, R_STATUS = 32'h04, R_LAST = 32'h08,
                      R_EXP  = 32'h0C, R_FCNT   = 32'h10, R_DATA = 32'h14,
                      R_INFO = 32'h18;
    localparam [31:0] S_BUSY = 32'h01, S_DONE = 32'h02, S_OVF = 32'h04,
                      S_SIZE = 32'h08, S_DVALID = 32'h10, S_DLAST = 32'h20;
    localparam [31:0] C_EN = 32'h1, C_CONT = 32'h2, C_SRC = 32'h4, C_IRQ = 32'h8;

    //--------------------------------------------------------------------------
    // clocks and reset
    //--------------------------------------------------------------------------
    reg clk   = 1'b0;
    reg pclk  = 1'b0;
    reg rst_n = 1'b0;

    always #CLK_HALF clk = ~clk;
    initial begin #PCLK_PHASE; forever #PCLK_HALF pclk = ~pclk; end

    //--------------------------------------------------------------------------
    // DUT
    //--------------------------------------------------------------------------
    reg  [3:0]  s_awid = 0, s_arid = 0;
    reg  [31:0] s_awaddr = 0, s_araddr = 0, s_wdata = 0;
    reg  [3:0]  s_wstrb = 4'hF;
    reg         s_awvalid = 0, s_wvalid = 0, s_arvalid = 0;
    reg         s_bready = 0, s_rready = 0;
    wire        s_awready, s_wready, s_bvalid, s_arready, s_rvalid, s_rlast;
    wire [3:0]  s_bid, s_rid;
    wire [1:0]  s_bresp, s_rresp;
    wire [31:0] s_rdata;

    reg         cam_vsync, cam_href;
    reg  [7:0]  cam_data;

    wire [31:0] str_tdata;
    wire        str_tvalid, str_tlast;
    reg         str_tready = 1'b0;
    wire        irq;

    nexa_cam_if #(
        .ID_W(4), .FMT(FMT),
        .VSYNC_BLANK_LEVEL(VSYNC_BLANK_LEVEL), .HREF_ACTIVE_LEVEL(HREF_ACTIVE_LEVEL),
        .FIFO_ADDR_W(FIFO_ADDR_W), .EXP_PIX_DEF(DEF_W * DEF_H)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .s_awid(s_awid), .s_awaddr(s_awaddr), .s_awvalid(s_awvalid), .s_awready(s_awready),
        .s_wdata(s_wdata), .s_wstrb(s_wstrb), .s_wvalid(s_wvalid), .s_wready(s_wready),
        .s_bid(s_bid), .s_bresp(s_bresp), .s_bvalid(s_bvalid), .s_bready(s_bready),
        .s_arid(s_arid), .s_araddr(s_araddr), .s_arvalid(s_arvalid), .s_arready(s_arready),
        .s_rid(s_rid), .s_rdata(s_rdata), .s_rresp(s_rresp), .s_rlast(s_rlast),
        .s_rvalid(s_rvalid), .s_rready(s_rready),
        .cam_pclk_i(pclk), .cam_vsync_i(cam_vsync), .cam_href_i(cam_href), .cam_data_i(cam_data),
        .str_tdata_o(str_tdata), .str_tvalid_o(str_tvalid),
        .str_tready_i(str_tready), .str_tlast_o(str_tlast),
        .irq_o(irq)
    );

    //--------------------------------------------------------------------------
    // optional: clear the unreset data registers (waveform cosmetics only)
    //--------------------------------------------------------------------------
    integer cx;
    initial if (CLEAN_X != 0) begin
        dut.u_rx.sh_q       = 32'd0;
        dut.u_rx.hold_q     = 32'd0;
        dut.u_rx.wr_data_o  = 32'd0;
        dut.u_fifo.rd_data_o = 33'd0;
        for (cx = 0; cx < FIFO_DEPTH; cx = cx + 1) dut.u_fifo.mem[cx] = 33'd0;
    end

    //--------------------------------------------------------------------------
    // check helpers
    //--------------------------------------------------------------------------
    integer errors = 0;

    task fail;
        input [511:0] msg;
        begin
            errors = errors + 1;
            $display("[%0t] FAIL: %0s", $time, msg);
        end
    endtask

    task check;
        input [31:0]  got;
        input [31:0]  exp;
        input [511:0] tag;
        begin
            if (got !== exp) begin
                errors = errors + 1;
                $display("[%0t] FAIL %0s: got 0x%08h expected 0x%08h", $time, tag, got, exp);
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // random source
    //--------------------------------------------------------------------------
    // One generator per process (camera, register bus, stream sink, test
    // sequence): the values then do not depend on the order in which a
    // simulator runs the processes inside the same time step, so every
    // simulator produces the same frames.
    reg [31:0] rnd_c = 32'h2468_ACE1;       // camera model (send_frame)
    reg [31:0] rnd_b = 32'h1357_9BDF;       // register-bus response delays
    reg [31:0] rnd_s = 32'h0F1E_2D3C;       // stream sink back-pressure
    reg [31:0] rnd_t = 32'h7A5C_3E91;       // test sequence (C12 sizes and modes)

    task rnd_next_c; begin rnd_c = rnd_c ^ (rnd_c << 13); rnd_c = rnd_c ^ (rnd_c >> 17); rnd_c = rnd_c ^ (rnd_c << 5); end endtask
    task rnd_next_b; begin rnd_b = rnd_b ^ (rnd_b << 13); rnd_b = rnd_b ^ (rnd_b >> 17); rnd_b = rnd_b ^ (rnd_b << 5); end endtask
    task rnd_next_s; begin rnd_s = rnd_s ^ (rnd_s << 13); rnd_s = rnd_s ^ (rnd_s >> 17); rnd_s = rnd_s ^ (rnd_s << 5); end endtask
    task rnd_next_t; begin rnd_t = rnd_t ^ (rnd_t << 13); rnd_t = rnd_t ^ (rnd_t >> 17); rnd_t = rnd_t ^ (rnd_t << 5); end endtask

    //--------------------------------------------------------------------------
    // knobs
    //--------------------------------------------------------------------------
    integer g_vblank    = 3;        // blanking lines before each frame
    integer g_hgap      = 6;        // idle cycles after every active line
    integer g_lead      = 0;        // cycles from VSYNC active to first HREF (-1 = random 0..3)
    integer g_resp_dly  = 0;        // 1 = random bready / rready delay
    integer g_tready    = 0;        // stream: 0 never ready, 1 always, 2 random 75 %

    //--------------------------------------------------------------------------
    // expected word list (what the DUT must have captured, in order)
    //--------------------------------------------------------------------------
    reg [15:0] pix [0:8191];                    // pixels of the frame being sent
    reg [31:0] ewd [0:8191];
    reg        ewl [0:8191];
    integer    ew_n       = 0;
    integer    ew_rd_cpu  = 0;
    integer    ew_rd_str  = 0;
    integer    fr_w, fr_h, fr_n;
    integer    cap_frames = 0;                  // frames the DUT must have counted
    integer    cap_n      = 0;                  // pixel count of the last captured frame
    integer    frames_sent = 0;
    integer    cam_line   = -1;                 // active line being sent, -1 = none

    task exp_clear;
        begin
            ew_n = 0; ew_rd_cpu = 0; ew_rd_str = 0;
        end
    endtask

    // largest height <= h for which a w-pixel-wide frame still fits the FIFO
    function integer fit_h;
        input integer w;
        input integer h;
        begin
            fit_h = ((h * w) > (FIFO_DEPTH * PPW)) ? ((FIFO_DEPTH * PPW) / w) : h;
            if (fit_h < 1) fit_h = 1;
        end
    endfunction

    task push_expected;
        integer wi, j, k, nw;
        reg [31:0] wv;
        begin
            nw = (fr_n + PPW - 1) / PPW;
            for (wi = 0; wi < nw; wi = wi + 1) begin
                wv = 32'd0;
                for (j = 0; j < PPW; j = j + 1) begin
                    k = wi * PPW + j;
                    if (k < fr_n) wv[PIX_W * j +: PIX_W] = pix[k][PIX_W-1:0];
                end
                ewd[ew_n] = wv;
                ewl[ew_n] = (wi == nw - 1);
                ew_n      = ew_n + 1;
            end
            cap_frames = cap_frames + 1;
            cap_n      = fr_n;
        end
    endtask

    //--------------------------------------------------------------------------
    // optional dump files for the external checker
    //--------------------------------------------------------------------------
    integer fd_s = 0, fd_r = 0;
    initial if (DUMP != 0) begin
        fd_s = $fopen("cam_sent.txt", "w");
        fd_r = $fopen("cam_rx.txt",   "w");
    end

    // a reset throws away a frame that is being captured: mark it in the log
    always @(negedge rst_n) if (DUMP != 0) $fwrite(fd_r, "RESET\n");

    // every word the receiver writes towards the FIFO (pclk domain)
    always @(posedge pclk) begin
        if (DUMP != 0 && dut.u_rx.wr_valid_o === 1'b1)
            $fwrite(fd_r, "%08x %0d\n", dut.u_rx.wr_data_o, dut.u_rx.wr_last_o);
    end

    //--------------------------------------------------------------------------
    // behavioral DVP camera
    //--------------------------------------------------------------------------
    task cam_tick;
        begin
            @(posedge pclk); #2;
        end
    endtask

    initial begin
        cam_vsync = BLK;
        cam_href  = ~HACT;
        cam_data  = 8'h00;
    end

    // Sends one frame. cap = 1: the DUT is expected to capture it, so its
    // packed words are appended to the expected list.
    task send_frame;
        input integer w;
        input integer h;
        input         cap;
        integer l, x, k, lead;
        begin
            fr_w = w; fr_h = h; fr_n = w * h;
            for (k = 0; k < fr_n; k = k + 1) begin
                rnd_next_c;
                pix[k] = (FMT == 2) ? rnd_c[15:0] : {8'h00, rnd_c[7:0]};
            end
            if (cap) push_expected;
            if (DUMP != 0) $fwrite(fd_s, "F %0d %0d %0d %0d\n", frames_sent, w, h, cap);

            cam_line = -1;
            for (l = 0; l < g_vblank; l = l + 1)
                for (x = 0; x < w * BPP + g_hgap; x = x + 1) begin
                    cam_tick; cam_vsync = BLK; cam_href = ~HACT; rnd_next_c; cam_data = rnd_c[7:0];
                end

            rnd_next_c;
            lead = (g_lead < 0) ? rnd_c[1:0] : g_lead;
            for (l = 0; l < h; l = l + 1) begin
                cam_line = l;
                if (l == 0)
                    repeat (lead) begin
                        cam_tick; cam_vsync = ~BLK; cam_href = ~HACT; rnd_next_c; cam_data = rnd_c[7:0];
                    end
                for (x = 0; x < w * BPP; x = x + 1) begin
                    cam_tick; cam_vsync = ~BLK; cam_href = HACT;
                    k = l * w + x / BPP;
                    if (FMT == 0)      cam_data = pix[k][7:0];
                    else if (FMT == 1) begin rnd_next_c; cam_data = (x % 2 == 0) ? pix[k][7:0] : rnd_c[7:0]; end
                    else               cam_data = (x % 2 == 0) ? pix[k][15:8] : pix[k][7:0];
                    if (DUMP != 0) $fwrite(fd_s, "%02x", cam_data);
                end
                if (DUMP != 0) $fwrite(fd_s, "\n");
                for (x = 0; x < g_hgap; x = x + 1) begin
                    cam_tick; cam_vsync = ~BLK; cam_href = ~HACT; rnd_next_c; cam_data = rnd_c[7:0];
                end
            end
            cam_tick; cam_vsync = BLK; cam_href = ~HACT;       // frame end
            cam_line = -1;
            frames_sent = frames_sent + 1;
        end
    endtask

    //--------------------------------------------------------------------------
    // AXI4 single-beat master
    //--------------------------------------------------------------------------
    reg [31:0] rd_data;
    reg [1:0]  rd_resp, wr_resp;
    reg [3:0]  idc = 4'd0;
    reg        src_allow = 1'b0;            // stream output may be valid (shadow of CTRL.SRC)

    task wait_clk;
        input integer n;
        begin
            repeat (n) @(posedge clk);
        end
    endtask

    task csr_wr_s;
        input [31:0] a;
        input [31:0] d;
        input [3:0]  st;
        integer k, dly;
        begin
            idc = idc + 4'd1;
            if (a[15:0] == R_CTRL[15:0] && st[0]) src_allow = src_allow | d[2];
            @(posedge clk); #1;
            s_awid = idc; s_awaddr = a; s_awvalid = 1'b1;
            s_wdata = d;  s_wstrb  = st; s_wvalid  = 1'b1;
            fork
                begin @(posedge clk); while (!s_awready) @(posedge clk); #1 s_awvalid = 1'b0; end
                begin @(posedge clk); while (!s_wready)  @(posedge clk); #1 s_wvalid  = 1'b0; end
            join
            @(posedge clk);
            while (!s_bvalid) @(posedge clk);
            wr_resp = s_bresp;
            if (s_bid !== idc) fail("bid does not echo awid");
            if (g_resp_dly) begin
                rnd_next_b; dly = rnd_b[1:0];
                for (k = 0; k < dly; k = k + 1) begin
                    @(posedge clk);
                    if (!s_bvalid || s_bresp !== wr_resp) fail("bvalid/bresp not held until bready");
                end
            end
            #1 s_bready = 1'b1;
            @(posedge clk);
            #1 s_bready = 1'b0;
            if (a[15:0] == R_CTRL[15:0] && st[0]) src_allow = d[2];
        end
    endtask

    task csr_wr;
        input [31:0] a;
        input [31:0] d;
        begin
            csr_wr_s(a, d, 4'hF);
        end
    endtask

    task csr_rd;
        input [31:0] a;
        integer k, dly;
        begin
            idc = idc + 4'd1;
            @(posedge clk); #1;
            s_arid = idc; s_araddr = a; s_arvalid = 1'b1;
            @(posedge clk);
            while (!s_arready) @(posedge clk);
            #1 s_arvalid = 1'b0;
            @(posedge clk);
            while (!s_rvalid) @(posedge clk);
            rd_data = s_rdata; rd_resp = s_rresp;
            if (s_rid !== idc)    fail("rid does not echo arid");
            if (s_rlast !== 1'b1) fail("rlast not 1");
            if (g_resp_dly) begin
                rnd_next_b; dly = rnd_b[1:0];
                for (k = 0; k < dly; k = k + 1) begin
                    @(posedge clk);
                    if (!s_rvalid || s_rdata !== rd_data) fail("rvalid/rdata not held until rready");
                end
            end
            #1 s_rready = 1'b1;
            @(posedge clk);
            #1 s_rready = 1'b0;
        end
    endtask

    task csr_rd_chk;                        // read + compare (masked) + expect OKAY
        input [31:0]  a;
        input [31:0]  mask;
        input [31:0]  exp;
        input [511:0] tag;
        begin
            csr_rd(a);
            check(rd_data & mask, exp, tag);
            check({30'd0, rd_resp}, 32'd0, "read response not OKAY");
        end
    endtask

    task wait_flag;                         // poll STATUS until (st & mask) == mask
        input [31:0]  mask;
        input integer max_polls;
        input [511:0] tag;
        integer n;
        reg     ok;
        begin
            ok = 1'b0; n = 0;
            while (!ok && n < max_polls) begin
                wait_clk(8);
                csr_rd(R_STATUS);
                if ((rd_data & mask) == mask) ok = 1'b1;
                n = n + 1;
            end
            if (!ok) fail(tag);
        end
    endtask

    //--------------------------------------------------------------------------
    // stream sink (random back-pressure) and monitors
    //--------------------------------------------------------------------------
    reg str_chk_en = 1'b0;
    integer str_words = 0;

    always @(posedge clk) begin
        case (g_tready)
            0:       str_tready <= 1'b0;
            1:       str_tready <= 1'b1;
            default: begin rnd_next_s; str_tready <= (rnd_s[9:8] != 2'b00); end
        endcase
    end

    always @(posedge clk) begin
        if (rst_n && str_chk_en && str_tvalid && str_tready) begin
            if (ew_rd_str >= ew_n) begin
                fail("unexpected stream word");
            end else begin
                if (str_tdata !== ewd[ew_rd_str]) begin
                    errors = errors + 1;
                    $display("[%0t] FAIL stream word %0d: got 0x%08h expected 0x%08h",
                             $time, ew_rd_str, str_tdata, ewd[ew_rd_str]);
                end
                if (str_tlast !== ewl[ew_rd_str]) begin
                    errors = errors + 1;
                    $display("[%0t] FAIL stream tlast at word %0d: got %b expected %b",
                             $time, ew_rd_str, str_tlast, ewl[ew_rd_str]);
                end
                ew_rd_str = ew_rd_str + 1;
            end
            str_words = str_words + 1;
        end
    end

    // AXI-Stream rule: tvalid stays high and data stable until tready
    reg        sv_d = 1'b0, sr_d = 1'b0, sl_d = 1'b0, rst_d = 1'b0;
    reg [31:0] sd_d = 32'd0;
    always @(posedge clk) begin
        if (rst_n && rst_d && sv_d && !sr_d) begin
            if (!str_tvalid)        fail("str_tvalid dropped before tready");
            if (str_tdata !== sd_d) fail("str_tdata changed while stalled");
            if (str_tlast !== sl_d) fail("str_tlast changed while stalled");
        end
        if (rst_n && str_tvalid && !src_allow) fail("str_tvalid high while SRC = 0");
        if (rst_n && str_tvalid && ((^{str_tdata, str_tlast}) === 1'bx)) fail("X on stream data while tvalid");
        if (rst_n && ((^{irq, str_tvalid, s_awready, s_wready, s_arready, s_bvalid, s_rvalid}) === 1'bx))
            fail("X on a control output");
        sv_d <= str_tvalid; sr_d <= str_tready; sd_d <= str_tdata; sl_d <= str_tlast;
        rst_d <= rst_n;
    end

    // response codes must be OKAY or SLVERR
    always @(posedge clk) begin
        if (rst_n && s_bvalid && (s_bresp !== 2'b00) && (s_bresp !== 2'b10)) fail("bresp not OKAY/SLVERR");
        if (rst_n && s_rvalid && (s_rresp !== 2'b00) && (s_rresp !== 2'b10)) fail("rresp not OKAY/SLVERR");
    end

    //--------------------------------------------------------------------------
    // watchdog
    //--------------------------------------------------------------------------
    initial begin
        #TIMEOUT_NS;
        $display("TB RESULT: FAIL (timeout)");
        $finish;
    end

    //--------------------------------------------------------------------------
    // reusable sequences
    //--------------------------------------------------------------------------
    // CPU pops n words, checking DATA_VALID / DATA_LAST before every pop
    task cpu_pop;
        input integer n;
        input [511:0] tag;
        integer i;
        begin
            for (i = 0; i < n; i = i + 1) begin
                if (ew_rd_cpu >= ew_n) begin
                    fail("cpu_pop beyond the expected words");
                end else begin
                    csr_rd(R_STATUS);
                    if (!(rd_data & S_DVALID)) fail("DATA_VALID low before a pop");
                    if (((rd_data & S_DLAST) != 32'd0) !== ewl[ew_rd_cpu]) begin
                        errors = errors + 1;
                        $display("[%0t] FAIL %0s: DATA_LAST wrong at word %0d", $time, tag, ew_rd_cpu);
                    end
                    csr_rd(R_DATA);
                    check(rd_data, ewd[ew_rd_cpu], tag);
                    check({30'd0, rd_resp}, 32'd0, "DATA read response not OKAY");
                    ew_rd_cpu = ew_rd_cpu + 1;
                end
            end
        end
    endtask

    // drop everything: CTRL = 0, pop the FIFO empty, clear the flags
    task quiesce;
        integer n;
        begin
            csr_wr(R_CTRL, 32'h0);
            wait_clk(60);
            csr_rd(R_STATUS);
            n = 0;
            while ((rd_data & S_DVALID) && n < 4 * FIFO_DEPTH) begin
                csr_rd(R_DATA);
                csr_rd(R_STATUS);
                n = n + 1;
            end
            csr_wr(R_STATUS, 32'hE);
            csr_wr(R_EXP, DEF_W * DEF_H);
            wait_clk(4);
            exp_clear;
            str_chk_en = 1'b0;
            g_tready   = 0;
        end
    endtask

    task wait_stream_drain;
        input integer max_polls;
        integer n;
        begin
            n = 0;
            while (ew_rd_str < ew_n && n < max_polls) begin
                wait_clk(20);
                n = n + 1;
            end
            if (ew_rd_str != ew_n) begin
                errors = errors + 1;
                $display("[%0t] FAIL stream drained %0d of %0d words", $time, ew_rd_str, ew_n);
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // test sequence
    //--------------------------------------------------------------------------
    integer i, j, it, n, c, nw, w, h, mode, ovf_h;
    reg [31:0] st, fc0;

    initial begin
        #200;
        rst_n = 1'b1;
        wait_clk(10);
        $display("=== tb_nexa_cam_full  FMT=%0d VSYNC_BLANK=%0d HREF_ACTIVE=%0d FIFO_ADDR_W=%0d clk_half=%0d pclk_half=%0d ===",
                 FMT, VSYNC_BLANK_LEVEL, HREF_ACTIVE_LEVEL, FIFO_ADDR_W, CLK_HALF, PCLK_HALF);

        // ---- C1: reset values ------------------------------------------------
        $display("C1  reset values");
        csr_rd_chk(R_INFO,   32'hFFFF_FFFF, (FMT << 8) | FIFO_ADDR_W, "C1 INFO");
        csr_rd_chk(R_EXP,    32'hFFFF_FFFF, DEF_W * DEF_H,            "C1 EXP_PIX default");
        csr_rd_chk(R_CTRL,   32'hFFFF_FFFF, 32'h0,                    "C1 CTRL");
        csr_rd_chk(R_STATUS, 32'hFFFF_FFFF, 32'h0,                    "C1 STATUS");
        csr_rd_chk(R_LAST,   32'hFFFF_FFFF, 32'h0,                    "C1 LAST_PIX");
        csr_rd_chk(R_FCNT,   32'hFFFF_FFFF, 32'h0,                    "C1 FRAME_CNT");
        csr_rd_chk(R_DATA,   32'hFFFF_FFFF, 32'h0,                    "C1 DATA (empty)");
        check(irq, 1'b0, "C1 irq");
        check(str_tvalid, 1'b0, "C1 str_tvalid");

        // ---- C2: CSR access, byte strobes, error responses -------------------
        $display("C2  CSR access and error responses");
        for (i = 0; i < 16; i = i + 1) begin
            csr_wr(R_CTRL, i);
            csr_rd_chk(R_CTRL, 32'hFFFF_FFFF, i, "C2 CTRL readback");
        end
        csr_wr(R_CTRL, 32'h0);
        csr_wr(R_EXP, 32'hFFFF_FFFF);
        csr_rd_chk(R_EXP, 32'hFFFF_FFFF, 32'h000F_FFFF, "C2 EXP is 20 bits");
        csr_wr_s(R_EXP, 32'h1234_5678, 4'b0001);
        csr_rd_chk(R_EXP, 32'hFFFF_FFFF, 32'h000F_FF78, "C2 EXP strb[0]");
        csr_wr_s(R_EXP, 32'h0000_3400, 4'b0010);
        csr_rd_chk(R_EXP, 32'hFFFF_FFFF, 32'h000F_3478, "C2 EXP strb[1]");
        csr_wr_s(R_EXP, 32'h00AB_0000, 4'b0100);
        csr_rd_chk(R_EXP, 32'hFFFF_FFFF, 32'h000B_3478, "C2 EXP strb[2]");
        csr_wr_s(R_EXP, 32'hFF00_0000, 4'b1000);
        csr_rd_chk(R_EXP, 32'hFFFF_FFFF, 32'h000B_3478, "C2 EXP strb[3] ignored");
        csr_wr(R_EXP, DEF_W * DEF_H);
        csr_wr(R_CTRL, 32'h8);
        csr_wr_s(R_CTRL, 32'h7, 4'b0010);                  // strobe[0] = 0: no effect
        csr_rd_chk(R_CTRL, 32'hFFFF_FFFF, 32'h8, "C2 CTRL needs wstrb[0]");
        csr_wr(R_CTRL, 32'h0);

        csr_wr(R_LAST, 32'h1);   check({30'd0, wr_resp}, 32'd2, "C2 write LAST_PIX -> SLVERR");
        csr_wr(R_FCNT, 32'h1);   check({30'd0, wr_resp}, 32'd2, "C2 write FRAME_CNT -> SLVERR");
        csr_wr(R_DATA, 32'h1);   check({30'd0, wr_resp}, 32'd2, "C2 write DATA -> SLVERR");
        csr_wr(R_INFO, 32'h1);   check({30'd0, wr_resp}, 32'd2, "C2 write INFO -> SLVERR");
        csr_wr(R_STATUS, 32'h0); check({30'd0, wr_resp}, 32'd0, "C2 write STATUS -> OKAY");
        csr_wr(R_CTRL, 32'h0);   check({30'd0, wr_resp}, 32'd0, "C2 write CTRL -> OKAY");
        csr_wr(32'h1C, 32'h1);   check({30'd0, wr_resp}, 32'd2, "C2 write 0x1C -> SLVERR");
        csr_wr(32'h40, 32'h1);   check({30'd0, wr_resp}, 32'd2, "C2 write 0x40 -> SLVERR");
        csr_rd(32'h1C);          check({30'd0, rd_resp}, 32'd2, "C2 read 0x1C -> SLVERR");
        csr_rd(32'h20);          check({30'd0, rd_resp}, 32'd2, "C2 read 0x20 -> SLVERR");
        csr_rd(32'hFFFC);        check({30'd0, rd_resp}, 32'd2, "C2 read 0xFFFC -> SLVERR");
        csr_rd_chk(R_LAST, 32'hFFFF_FFFF, 32'h0, "C2 LAST_PIX unchanged");
        csr_rd_chk(R_FCNT, 32'hFFFF_FFFF, 32'h0, "C2 FRAME_CNT unchanged");
        csr_rd_chk(R_INFO, 32'hFFFF_FFFF, (FMT << 8) | FIFO_ADDR_W, "C2 INFO unchanged");

        // ---- C3: no capture while EN = 0 ------------------------------------
        $display("C3  no capture while EN = 0");
        send_frame(DEF_W, DEF_H, 1'b0);
        send_frame(DEF_W, DEF_H, 1'b0);
        wait_clk(60);
        csr_rd_chk(R_STATUS, 32'hFFFF_FFFF, 32'h0, "C3 STATUS idle");
        csr_rd_chk(R_FCNT,   32'hFFFF_FFFF, 32'h0, "C3 FRAME_CNT");
        csr_rd_chk(R_LAST,   32'hFFFF_FFFF, 32'h0, "C3 LAST_PIX");
        check(irq, 1'b0, "C3 irq");

        // ---- C4: single shot, CPU pop ---------------------------------------
        $display("C4  single shot capture + CPU pop");
        csr_wr(R_CTRL, C_EN | C_IRQ);
        send_frame(DEF_W, DEF_H, 1'b1);
        wait_flag(S_DONE, 100, "C4 frame never completed");
        wait_clk(6);
        nw = (DEF_W * DEF_H + PPW - 1) / PPW;
        csr_rd_chk(R_STATUS, 32'h0000_000F, S_DONE,           "C4 STATUS flags (DONE only)");
        csr_rd_chk(R_STATUS, 32'h0000_0010, S_DVALID,         "C4 DATA_VALID");
        csr_rd_chk(R_LAST,   32'hFFFF_FFFF, DEF_W * DEF_H,    "C4 LAST_PIX");
        csr_rd_chk(R_FCNT,   32'hFFFF_FFFF, cap_frames,       "C4 FRAME_CNT");
        csr_rd_chk(R_CTRL,   32'hFFFF_FFFF, C_IRQ,            "C4 EN self-cleared");
        check(irq, 1'b1, "C4 irq");
        cpu_pop(nw, "C4 word");
        csr_rd_chk(R_STATUS, 32'h0000_0030, 32'h0,            "C4 FIFO empty after pops");
        csr_rd_chk(R_DATA,   32'hFFFF_FFFF, 32'h0,            "C4 DATA when empty");
        csr_wr(R_STATUS, 32'hE);
        csr_rd_chk(R_STATUS, 32'h0000_000F, 32'h0,            "C4 flags cleared (W1C)");
        wait_clk(4);
        check(irq, 1'b0, "C4 irq cleared");
        send_frame(DEF_W, DEF_H, 1'b0);                       // EN is clear: not captured
        wait_clk(60);
        csr_rd_chk(R_FCNT,   32'hFFFF_FFFF, cap_frames,       "C4 FRAME_CNT after ignored frame");
        csr_rd_chk(R_STATUS, 32'hFFFF_FFFF, 32'h0,            "C4 STATUS after ignored frame");
        quiesce;

        // ---- C5: EN set in the middle of a frame ----------------------------
        $display("C5  EN set mid-frame: captured from the next frame");
        fc0 = cap_frames;
        fork
            send_frame(DEF_W, DEF_H + 3, 1'b0);
            begin
                wait (cam_line >= 2);
                #30;
                csr_wr(R_CTRL, C_EN);
            end
        join
        wait_clk(60);
        csr_rd_chk(R_STATUS, 32'hFFFF_FFFF, 32'h0,       "C5 no partial frame captured");
        csr_rd_chk(R_FCNT,   32'hFFFF_FFFF, fc0,         "C5 FRAME_CNT unchanged");
        csr_rd_chk(R_CTRL,   32'hFFFF_FFFF, C_EN,        "C5 EN still set");
        send_frame(DEF_W, DEF_H, 1'b1);
        wait_flag(S_DONE, 100, "C5 next frame not captured");
        nw = (DEF_W * DEF_H + PPW - 1) / PPW;
        csr_rd_chk(R_FCNT, 32'hFFFF_FFFF, cap_frames, "C5 FRAME_CNT");
        cpu_pop(nw, "C5 word");
        quiesce;

        // ---- C6: SIZE_ERR and W1C rules -------------------------------------
        $display("C6  SIZE_ERR, partial last word and W1C");
        for (i = 0; i < 4; i = i + 1) begin
            case (i)
                0: begin w = 7; h = fit_h(7, 5); c = w * h + 1; end   // EXP = N + 1
                1: begin w = 7; h = fit_h(7, 5); c = w * h - 3; end   // EXP = N - 3
                2: begin w = 5; h = fit_h(5, 3); c = w * h;     end   // EXP = N: no error
                default: begin w = 1; h = 1;     c = 1;         end   // single pixel
            endcase
            csr_wr(R_EXP, c);
            csr_wr(R_CTRL, C_EN);
            send_frame(w, h, 1'b1);
            wait_flag(S_DONE, 100, "C6 frame never completed");
            wait_clk(6);
            csr_rd_chk(R_LAST, 32'hFFFF_FFFF, w * h, "C6 LAST_PIX");
            if (c != w * h) csr_rd_chk(R_STATUS, 32'h0000_000F, S_DONE | S_SIZE, "C6 SIZE_ERR + DONE");
            else            csr_rd_chk(R_STATUS, 32'h0000_000F, S_DONE,          "C6 no SIZE_ERR");
            nw = (w * h + PPW - 1) / PPW;
            cpu_pop(nw, "C6 word");
            if (c != w * h) begin
                if (i % 2 == 0) begin
                    csr_wr(R_STATUS, 32'h2);                                     // clear DONE only
                    csr_rd_chk(R_STATUS, 32'h0000_000F, S_SIZE, "C6 W1C clears only the written bit");
                    csr_wr_s(R_STATUS, 32'hE, 4'b0010);                          // wstrb[0] = 0
                    csr_rd_chk(R_STATUS, 32'h0000_000F, S_SIZE, "C6 W1C needs wstrb[0]");
                    csr_wr(R_STATUS, 32'h0);
                    csr_rd_chk(R_STATUS, 32'h0000_000F, S_SIZE, "C6 writing 0 clears nothing");
                    csr_wr(R_STATUS, 32'h8);
                    csr_rd_chk(R_STATUS, 32'h0000_000F, 32'h0, "C6 SIZE_ERR cleared");
                end else begin
                    csr_wr(R_STATUS, 32'h8);                                     // clear SIZE_ERR only
                    csr_rd_chk(R_STATUS, 32'h0000_000F, S_DONE, "C6 clearing SIZE_ERR keeps DONE");
                    csr_wr(R_STATUS, 32'h4);                                     // clear OVERFLOW only
                    csr_rd_chk(R_STATUS, 32'h0000_000F, S_DONE, "C6 clearing OVF keeps DONE");
                    csr_wr(R_STATUS, 32'h2);
                    csr_rd_chk(R_STATUS, 32'h0000_000F, 32'h0, "C6 DONE cleared");
                end
            end else begin
                csr_wr(R_STATUS, 32'hE);
            end
        end
        quiesce;

        // ---- C7: IRQ gating --------------------------------------------------
        $display("C7  IRQ gating");
        csr_wr(R_EXP, DEF_W * DEF_H + 2);                    // force a SIZE_ERR as well
        csr_wr(R_CTRL, C_EN);                                // IRQ_EN = 0
        send_frame(DEF_W, DEF_H, 1'b1);
        wait_flag(S_DONE, 100, "C7 frame never completed");
        wait_clk(20);
        check(irq, 1'b0, "C7 irq stays low with IRQ_EN = 0");
        csr_wr(R_CTRL, C_IRQ);
        wait_clk(6);
        check(irq, 1'b1, "C7 irq rises when IRQ_EN is set");
        csr_wr(R_STATUS, S_DONE);
        wait_clk(6);
        check(irq, 1'b1, "C7 irq held by SIZE_ERR");
        csr_wr(R_STATUS, S_SIZE);
        wait_clk(6);
        check(irq, 1'b0, "C7 irq low when all flags are clear");
        cpu_pop((DEF_W * DEF_H + PPW - 1) / PPW, "C7 word");
        quiesce;

        // ---- C8: continuous stream mode, random back-pressure ----------------
        $display("C8  continuous stream mode, random back-pressure, EN cleared mid-frame");
        g_lead = -1; g_tready = 2; str_chk_en = 1'b1;
        h = fit_h(9, 6);
        csr_wr(R_EXP, 9 * h);
        csr_wr(R_CTRL, C_EN | C_CONT | C_SRC);
        fc0 = cap_frames;
        for (i = 0; i < 5; i = i + 1) send_frame(9, h, 1'b1);
        wait_stream_drain(300);
        wait_clk(40);
        csr_rd_chk(R_FCNT,   32'hFFFF_FFFF, cap_frames,       "C8 FRAME_CNT after 5 frames");
        csr_rd_chk(R_LAST,   32'hFFFF_FFFF, 9 * h,            "C8 LAST_PIX");
        csr_rd_chk(R_STATUS, 32'h0000_000F, S_DONE,           "C8 flags (DONE, no OVF/SIZE)");
        // EN cleared in the middle of a frame: that frame still completes intact.
        // The frame needs at least 3 lines so that "line 2" exists even when the
        // FIFO is tiny and h was shrunk to 1.
        csr_wr(R_EXP, 9 * (h + 3));
        fork
            send_frame(9, h + 3, 1'b1);
            begin
                wait (cam_line >= 2);
                #30;
                csr_wr(R_CTRL, C_CONT | C_SRC);              // EN = 0
            end
        join
        wait_stream_drain(300);
        wait_clk(40);
        csr_rd_chk(R_FCNT, 32'hFFFF_FFFF, cap_frames, "C8 FRAME_CNT: frame in flight finished");
        send_frame(9, h, 1'b0);                              // EN = 0: ignored
        wait_clk(60);
        csr_rd_chk(R_FCNT, 32'hFFFF_FFFF, cap_frames, "C8 FRAME_CNT: next frame ignored");
        check(ew_rd_str, ew_n, "C8 every expected word streamed");
        g_lead = 0;
        quiesce;

        // ---- C9: stalled stream, DATA register in stream mode ----------------
        $display("C9  stalled stream, DATA register returns 0 in stream mode");
        g_tready = 0; str_chk_en = 1'b0;
        csr_wr(R_CTRL, C_EN | C_SRC);
        send_frame(DEF_W, DEF_H, 1'b1);
        wait_flag(S_DONE, 100, "C9 frame never completed");
        wait_clk(10);
        check(str_tvalid, 1'b1,   "C9 tvalid while stalled");
        check(str_tdata,  ewd[0], "C9 tdata = first word");
        check(str_tlast,  ewl[0], "C9 tlast of first word");
        csr_rd_chk(R_DATA,   32'hFFFF_FFFF, 32'h0, "C9 DATA reads 0 in stream mode");
        csr_rd_chk(R_STATUS, 32'h0000_0010, S_DVALID, "C9 FIFO not popped by the DATA read");
        check(str_tdata,  ewd[0], "C9 tdata unchanged after DATA read");
        wait_clk(40);
        check(str_tvalid, 1'b1,   "C9 tvalid held");
        str_chk_en = 1'b1; g_tready = 1;
        wait_stream_drain(100);
        csr_rd_chk(R_STATUS, 32'h0000_0030, 32'h0, "C9 FIFO empty after streaming");
        quiesce;

        // ---- C10: FIFO overflow and recovery ---------------------------------
        $display("C10 FIFO overflow and recovery");
        w = 40;
        ovf_h = ((FIFO_DEPTH + 8) * PPW) / w + 1;
        csr_wr(R_EXP, w * ovf_h);
        csr_wr(R_CTRL, C_EN);                                // CPU mode, nobody pops
        send_frame(w, ovf_h, 1'b1);
        wait_flag(S_DONE, 200, "C10 frame never completed");
        wait_clk(10);
        csr_rd_chk(R_STATUS, 32'h0000_000F, S_DONE | S_OVF, "C10 DONE + OVERFLOW (no SIZE_ERR)");
        c = 0;
        csr_rd(R_STATUS);
        while ((rd_data & S_DVALID) && c < FIFO_DEPTH + 8) begin
            if (rd_data & S_DLAST) fail("C10 DATA_LAST set although the last word was dropped");
            csr_rd(R_DATA);
            if (c < ew_n) check(rd_data, ewd[c], "C10 kept word is the frame prefix");
            c = c + 1;
            csr_rd(R_STATUS);
        end
        $display("    FIFO kept %0d of %0d words", c, ew_n);
        if (c < FIFO_DEPTH || c > FIFO_DEPTH + 1) begin
            errors = errors + 1;
            $display("[%0t] FAIL C10 unexpected FIFO capacity %0d (depth %0d)", $time, c, FIFO_DEPTH);
        end
        csr_wr(R_STATUS, S_DONE | S_SIZE);                   // clear the other flags only
        csr_rd_chk(R_STATUS, 32'h0000_000F, S_OVF, "C10 OVERFLOW survives clearing other flags");
        csr_wr(R_STATUS, S_OVF);
        csr_rd_chk(R_STATUS, 32'h0000_000F, 32'h0, "C10 OVERFLOW cleared by its own bit");
        quiesce;
        csr_wr(R_CTRL, C_EN);                                // recovery: a normal frame
        send_frame(DEF_W, DEF_H, 1'b1);
        wait_flag(S_DONE, 100, "C10 recovery frame never completed");
        csr_rd_chk(R_STATUS, 32'h0000_000F, S_DONE, "C10 recovery: no overflow");
        cpu_pop((DEF_W * DEF_H + PPW - 1) / PPW, "C10 recovery word");
        quiesce;

        // ---- C11: reset in the middle of a capture ---------------------------
        $display("C11 reset in the middle of a capture");
        csr_wr(R_EXP, DEF_W * DEF_H + 5);
        csr_wr(R_CTRL, C_EN | C_CONT | C_IRQ);
        fork
            send_frame(DEF_W, DEF_H + 4, 1'b0);
            begin
                wait (cam_line >= 3);
                #50;
                rst_n = 1'b0;
                #1;
                if (irq !== 1'b0 || str_tvalid !== 1'b0) begin errors = errors + 1; $display("[%0t] FAIL C11 outputs not idle in reset", $time); end
                wait_clk(5);
                #1 rst_n = 1'b1;
                src_allow = 1'b0; cap_frames = 0; exp_clear;
            end
        join
        wait_clk(40);
        csr_rd_chk(R_CTRL,   32'hFFFF_FFFF, 32'h0,          "C11 CTRL reset");
        csr_rd_chk(R_STATUS, 32'hFFFF_FFFF, 32'h0,          "C11 STATUS reset");
        csr_rd_chk(R_FCNT,   32'hFFFF_FFFF, 32'h0,          "C11 FRAME_CNT reset");
        csr_rd_chk(R_LAST,   32'hFFFF_FFFF, 32'h0,          "C11 LAST_PIX reset");
        csr_rd_chk(R_EXP,    32'hFFFF_FFFF, DEF_W * DEF_H,  "C11 EXP_PIX reset");
        csr_rd_chk(R_DATA,   32'hFFFF_FFFF, 32'h0,          "C11 FIFO empty after reset");
        csr_wr(R_CTRL, C_EN);
        send_frame(DEF_W, DEF_H, 1'b1);
        wait_flag(S_DONE, 100, "C11 capture after reset never completed");
        csr_rd_chk(R_STATUS, 32'h0000_000F, S_DONE, "C11 clean capture after reset");
        csr_rd_chk(R_FCNT,   32'hFFFF_FFFF, 32'd1,  "C11 FRAME_CNT after reset");
        cpu_pop((DEF_W * DEF_H + PPW - 1) / PPW, "C11 word");
        quiesce;

        // ---- C12: random frames (size, timing, CPU or stream path) -----------
        $display("C12 random frames (%0d)", NUM_RANDOM);
        g_resp_dly = 1;
        for (it = 0; it < NUM_RANDOM; it = it + 1) begin
            rnd_next_t; w = 1 + (rnd_t[7:0] % 13);
            rnd_next_t; h = fit_h(w, 1 + (rnd_t[7:0] % 7));
            rnd_next_t; mode = rnd_t[8];
            g_lead  = -1;
            rnd_next_t; g_hgap = 2 + (rnd_t[3:0] % 6);
            g_vblank = 2 + rnd_t[5];
            exp_clear;
            csr_wr(R_EXP, w * h);
            if (mode) begin
                g_tready = 2; str_chk_en = 1'b1;
                csr_wr(R_CTRL, C_EN | C_SRC);
            end else begin
                g_tready = 0; str_chk_en = 1'b0;
                csr_wr(R_CTRL, C_EN);
            end
            send_frame(w, h, 1'b1);
            wait_flag(S_DONE, 100, "C12 frame never completed");
            wait_clk(6);
            csr_rd_chk(R_STATUS, 32'h0000_000F, S_DONE,   "C12 flags");
            csr_rd_chk(R_LAST,   32'hFFFF_FFFF, w * h,    "C12 LAST_PIX");
            csr_rd_chk(R_FCNT,   32'hFFFF_FFFF, cap_frames, "C12 FRAME_CNT");
            if (mode) wait_stream_drain(100);
            else      cpu_pop((w * h + PPW - 1) / PPW, "C12 word");
            csr_rd_chk(R_STATUS, 32'h0000_0030, 32'h0,    "C12 FIFO empty");
            csr_wr(R_STATUS, 32'hE);
            csr_wr(R_CTRL, 32'h0);
            str_chk_en = 1'b0;
        end
        g_resp_dly = 0; g_lead = 0; g_hgap = 6; g_vblank = 3;

        // ---- C13: large frame: LAST_PIX / EXP_PIX / counters wider than 10 bits ---
        // A 640x480 sensor frame is 307200 pixels (19 bits); a counter that is
        // truncated shows up only with frames this big, not with the small ones.
        $display("C13 large frame: 100 x 50 = 5000 pixels");
        exp_clear;
        w = 100; h = 50;
        csr_wr(R_EXP, w * h);
        g_tready = 1; str_chk_en = 1'b1;
        csr_wr(R_CTRL, C_EN | C_SRC);
        send_frame(w, h, 1'b1);
        wait_flag(S_DONE, 200, "C13 large frame never completed");
        wait_stream_drain(400);
        csr_rd_chk(R_STATUS, 32'h0000_000F, S_DONE,       "C13 flags (no SIZE_ERR, no OVF)");
        csr_rd_chk(R_LAST,   32'hFFFF_FFFF, w * h,        "C13 LAST_PIX = 5000");
        csr_rd_chk(R_FCNT,   32'hFFFF_FFFF, cap_frames,   "C13 FRAME_CNT");
        csr_wr(R_EXP, w * h - 1);                          // off by one: must flag SIZE_ERR
        csr_wr(R_STATUS, 32'hE);
        exp_clear;
        csr_wr(R_CTRL, C_EN | C_SRC);
        send_frame(w, h, 1'b1);
        wait_flag(S_DONE, 200, "C13 second large frame never completed");
        wait_stream_drain(400);
        csr_rd_chk(R_STATUS, 32'h0000_000F, S_DONE | S_SIZE, "C13 SIZE_ERR on a large frame");
        quiesce;

        // ---- summary ---------------------------------------------------------
        $display("----------------------------------------------");
        $display(" frames sent     : %0d", frames_sent);
        $display(" stream words    : %0d", str_words);
        $display(" errors          : %0d", errors);
        if (errors == 0) $display("TB RESULT: PASS");
        else             $display("TB RESULT: FAIL (%0d errors)", errors);
        if (DUMP != 0) begin $fclose(fd_s); $fclose(fd_r); end
        $finish;
    end

endmodule
