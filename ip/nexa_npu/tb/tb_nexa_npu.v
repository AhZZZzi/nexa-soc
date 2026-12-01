//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_npu.v
//  Module      : tb_nexa_npu
//  Description : Self-checking testbench for nexa_npu_top. The NPU master is
//                connected to a real nexa_axi_sram through random-stall gates;
//                the registers are driven by AXI4 single-beat tasks.
//  Clock/Reset : 100 MHz clock, active-low reset
//                P1-P3 fused 2x2 max-pool, K1-K2 1x1 kernel, KP1-KP2 both.
//  Version     : 1.1
//  Notes       : The testbench builds random input / weights / biases, packs
//                them in the NPU memory layouts, runs the layer and compares
//                EVERY output byte with a reference convolution computed here,
//                plus guard bytes around the output (stray writes).
//                Layers : L1 1 channel in / LANES out, L2 3 in / 2*LANES out,
//                L3 non-square with heavy saturation, L4 4 in / 3*LANES out
//                + shift 0 + 8 channels in, L5 random stalls on every AXI
//                channel, L6 big image (cycle count), L7 config lock + interrupt.
//                Errors : bad dimensions, misaligned addresses, too many output
//                channels, input too large, weights too large.
//                Override from the vsim line, for example -gLANES=4.
//                Last line printed: TB RESULT: PASS or TB RESULT: FAIL.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_npu;

    parameter LANES    = 8;
    parameter SEED     = 11;
    parameter TIMEOUT_CYCLES = 8000000;

    localparam MAX_OG  = 8;
    localparam FIFO_AW = 3;
    localparam [7:0] C_LANES   = LANES;
    localparam [7:0] C_TOOMANY = MAX_OG * LANES + LANES;     // one group too many
    localparam [7:0] C_MAXCOUT = MAX_OG * LANES;
    localparam [7:0] C_NOTMULT = LANES + 1;                  // never a multiple of LANES
    localparam BIG     = (LANES <= 8) ? 64 : 40;             // big image that still fits the 64 KB SRAM

    localparam [31:0] IN_BASE   = 32'h0000_0000;
    localparam [31:0] WGT_BASE  = 32'h0000_4000;
    localparam [31:0] BIAS_BASE = 32'h0000_5000;
    localparam [31:0] OUT_BASE  = 32'h0000_6000;
    localparam [31:0] MEM_BYTES = 32'h0001_0000;                 // 64 KB SRAM

    localparam [15:0] R_CTRL = 16'h00, R_STATUS = 16'h04, R_IN = 16'h08, R_WGT = 16'h0C,
                      R_BIAS = 16'h10, R_OUT = 16'h14, R_DIM = 16'h18, R_QUANT = 16'h1C,
                      R_INFO = 16'h20, R_CYC = 16'h24;

    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    integer errors = 0;
    integer checks = 0;
    integer rseed  = SEED;
    integer cyc    = 0;
    always @(posedge clk) cyc <= cyc + 1;

    //--------------------------------------------------------------------------
    // wires
    //--------------------------------------------------------------------------
    reg  [3:0]  c_awid = 0, c_arid = 0;
    reg  [31:0] c_awaddr = 0, c_araddr = 0, c_wdata = 0;
    reg  [3:0]  c_wstrb = 4'hF;
    reg         c_awvalid = 0, c_wvalid = 0, c_arvalid = 0;
    reg         c_bready = 1, c_rready = 1;
    wire        c_awready, c_wready, c_bvalid, c_arready, c_rvalid, c_rlast;
    wire [3:0]  c_bid, c_rid;
    wire [1:0]  c_bresp, c_rresp;
    wire [31:0] c_rdata;
    wire        irq;

    wire [3:0]  m_awid, m_arid, m_bid, m_rid;
    wire [31:0] m_awaddr, m_araddr, m_wdata, m_rdata;
    wire [7:0]  m_awlen, m_arlen;
    wire [2:0]  m_awsize, m_arsize;
    wire [1:0]  m_awburst, m_arburst, m_bresp, m_rresp;
    wire [3:0]  m_wstrb;
    wire        m_awvalid, m_awready, m_wvalid, m_wready, m_wlast;
    wire        m_bvalid, m_bready, m_arvalid, m_arready, m_rvalid, m_rready, m_rlast;

    // memory side of the stall gates
    wire        s_awvalid, s_awready, s_wvalid, s_wready, s_bvalid, s_bready;
    wire        s_arvalid, s_arready, s_rvalid, s_rready;

    integer stall_pct = 0;
    reg [31:0] rnd = 0;
    reg g_aw = 1, g_w = 1, g_b = 1, g_ar = 1, g_r = 1;
    always @(posedge clk) begin
        rnd  <= $random(rseed);
        g_aw <= ((rnd[7:0]   % 100) >= stall_pct);
        g_w  <= ((rnd[15:8]  % 100) >= stall_pct);
        g_b  <= ((rnd[23:16] % 100) >= stall_pct);
        g_ar <= ((rnd[31:24] % 100) >= stall_pct);
        g_r  <= (((rnd[11:4] ^ rnd[27:20]) % 100) >= stall_pct);
    end

    assign s_awvalid = m_awvalid & g_aw;   assign m_awready = s_awready & g_aw;
    assign s_wvalid  = m_wvalid  & g_w;    assign m_wready  = s_wready  & g_w;
    assign m_bvalid  = s_bvalid  & g_b;    assign s_bready  = m_bready  & g_b;
    assign s_arvalid = m_arvalid & g_ar;   assign m_arready = s_arready & g_ar;
    assign m_rvalid  = s_rvalid  & g_r;    assign s_rready  = m_rready  & g_r;

    nexa_npu_top #(.ID_W(4), .LANES(LANES), .LANES_LOG2($clog2(LANES)),
                   .IBUF_AW(14), .WBUF_AW(11), .BBUF_AW(3), .FIFO_AW(FIFO_AW)) dut (
        .clk(clk), .rst_n(rst_n),
        .c_awid(c_awid), .c_awaddr(c_awaddr), .c_awvalid(c_awvalid), .c_awready(c_awready),
        .c_wdata(c_wdata), .c_wstrb(c_wstrb), .c_wvalid(c_wvalid), .c_wready(c_wready),
        .c_bid(c_bid), .c_bresp(c_bresp), .c_bvalid(c_bvalid), .c_bready(c_bready),
        .c_arid(c_arid), .c_araddr(c_araddr), .c_arvalid(c_arvalid), .c_arready(c_arready),
        .c_rid(c_rid), .c_rdata(c_rdata), .c_rresp(c_rresp), .c_rlast(c_rlast),
        .c_rvalid(c_rvalid), .c_rready(c_rready),
        .m_awid(m_awid), .m_awaddr(m_awaddr), .m_awlen(m_awlen), .m_awsize(m_awsize),
        .m_awburst(m_awburst), .m_awvalid(m_awvalid), .m_awready(m_awready),
        .m_wdata(m_wdata), .m_wstrb(m_wstrb), .m_wlast(m_wlast),
        .m_wvalid(m_wvalid), .m_wready(m_wready),
        .m_bid(m_bid), .m_bresp(m_bresp), .m_bvalid(m_bvalid), .m_bready(m_bready),
        .m_arid(m_arid), .m_araddr(m_araddr), .m_arlen(m_arlen), .m_arsize(m_arsize),
        .m_arburst(m_arburst), .m_arvalid(m_arvalid), .m_arready(m_arready),
        .m_rid(m_rid), .m_rdata(m_rdata), .m_rresp(m_rresp), .m_rlast(m_rlast),
        .m_rvalid(m_rvalid), .m_rready(m_rready),
        .irq_o(irq)
    );

    nexa_axi_sram #(.ID_W(4), .ADDR_BITS(14)) sram (                  // 64 KB
        .clk(clk), .rst_n(rst_n),
        .s_awid(m_awid), .s_awaddr(m_awaddr), .s_awlen(m_awlen), .s_awsize(m_awsize),
        .s_awvalid(s_awvalid), .s_awready(s_awready),
        .s_wdata(m_wdata), .s_wstrb(m_wstrb), .s_wlast(m_wlast),
        .s_wvalid(s_wvalid), .s_wready(s_wready),
        .s_bid(m_bid), .s_bresp(m_bresp), .s_bvalid(s_bvalid), .s_bready(s_bready),
        .s_arid(m_arid), .s_araddr(m_araddr), .s_arlen(m_arlen), .s_arsize(m_arsize),
        .s_arvalid(s_arvalid), .s_arready(s_arready),
        .s_rid(m_rid), .s_rdata(m_rdata), .s_rresp(m_rresp), .s_rlast(m_rlast),
        .s_rvalid(s_rvalid), .s_rready(s_rready)
    );

    //--------------------------------------------------------------------------
    // check helpers
    //--------------------------------------------------------------------------
    task check;
        input [31:0]     got;
        input [31:0]     exp;
        input [8*30-1:0] tag;
        begin
            checks = checks + 1;
            if (got !== exp) begin
                errors = errors + 1;
                if (errors <= 30)
                    $display("[%0t] FAIL %0s: got 0x%08h expected 0x%08h", $time, tag, got, exp);
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // memory back door (byte and word access)
    //--------------------------------------------------------------------------
    task mem_wr8;
        input [31:0] addr;
        input [7:0]  d;
        integer w;
        begin
            w = addr >> 2;
            case (addr[1:0])
                2'd0: sram.u_mem.g_ram.g_lane[0].lane[w] = d;
                2'd1: sram.u_mem.g_ram.g_lane[1].lane[w] = d;
                2'd2: sram.u_mem.g_ram.g_lane[2].lane[w] = d;
                default: sram.u_mem.g_ram.g_lane[3].lane[w] = d;
            endcase
        end
    endtask

    function [7:0] mem_rd8;
        input [31:0] addr;
        integer w;
        begin
            w = addr >> 2;
            case (addr[1:0])
                2'd0: mem_rd8 = sram.u_mem.g_ram.g_lane[0].lane[w];
                2'd1: mem_rd8 = sram.u_mem.g_ram.g_lane[1].lane[w];
                2'd2: mem_rd8 = sram.u_mem.g_ram.g_lane[2].lane[w];
                default: mem_rd8 = sram.u_mem.g_ram.g_lane[3].lane[w];
            endcase
        end
    endfunction

    task mem_wr32;
        input [31:0] addr;
        input [31:0] d;
        begin
            mem_wr8(addr,     d[7:0]);
            mem_wr8(addr + 1, d[15:8]);
            mem_wr8(addr + 2, d[23:16]);
            mem_wr8(addr + 3, d[31:24]);
        end
    endtask

    task mem_fill;                                  // whole SRAM := pattern
        input [7:0] pat;
        integer k;
        begin
            for (k = 0; k < MEM_BYTES; k = k + 1) mem_wr8(k, pat);
        end
    endtask

    //--------------------------------------------------------------------------
    // register master
    //--------------------------------------------------------------------------
    reg [31:0] rd_data;
    reg [1:0]  rd_resp, wr_resp;

    task cfg_wr;
        input [15:0] off;
        input [31:0] d;
        begin
            @(posedge clk); #1;
            c_awaddr = off; c_awvalid = 1'b1; c_wdata = d; c_wstrb = 4'hF; c_wvalid = 1'b1;
            @(posedge clk); #1;
            c_awvalid = 1'b0; c_wvalid = 1'b0;
            while (!c_bvalid) begin @(posedge clk); #1; end
            wr_resp = c_bresp;
            @(posedge clk); #1;
        end
    endtask

    task cfg_rd;
        input [15:0] off;
        begin
            @(posedge clk); #1;
            c_araddr = off; c_arvalid = 1'b1;
            @(posedge clk); #1;
            c_arvalid = 1'b0;
            while (!c_rvalid) begin @(posedge clk); #1; end
            rd_data = c_rdata; rd_resp = c_rresp;
            @(posedge clk); #1;
        end
    endtask

    task wait_done;
        output ok;
        integer t0;
        begin
            t0 = cyc; ok = 1'b0;
            cfg_rd(R_STATUS);
            while (!(rd_data & 32'h2) && (cyc - t0) < 2000000) begin
                repeat (20) @(posedge clk);
                cfg_rd(R_STATUS);
            end
            if (rd_data & 32'h2) ok = 1'b1;
            else begin errors = errors + 1; $display("FAIL: NPU did not finish"); end
        end
    endtask

    //--------------------------------------------------------------------------
    // reference model
    //--------------------------------------------------------------------------
    reg signed [7:0]   in_img [0:16383];
    reg signed [7:0]   wref   [0:8191];             // [co*taps + t]
    reg signed [31:0]  bref   [0:255];
    reg signed [7:0]   exp_out [0:49151];

    function integer quant;
        input integer acc;
        input integer shift;
        input         relu;
        integer y, r;
        begin
            r = (shift == 0) ? 0 : (1 << (shift - 1));
            y = (acc + r) >>> shift;
            if (relu) begin
                if (y < 0)   y = 0;
                if (y > 127) y = 127;
            end else begin
                if (y < -128) y = -128;
                if (y > 127)  y = 127;
            end
            quant = y;
        end
    endfunction

    function integer rnd_range;
        input integer n;
        integer r;
        begin r = $random(rseed); if (r < 0) r = -r; rnd_range = r % n; end
    endfunction

    // layer options (0 = plain 3x3 convolution, as in the older tests)
    integer lk1   = 0;                              // 1: 1x1 kernel
    integer lpool = 0;                              // 1: fused 2x2 max-pool
    reg signed [7:0] conv_out [0:49151];            // result before pooling

    // build random data, pack it in memory, compute the expected output
    integer lw, lh, lcin, lcout, lshift, lrelu;
    integer taps, ow, oh, og_n;

    task build_layer;
        input integer w, h, cin, cout, shift, relu;
        input integer wmag;                         // weight / input magnitude limit
        integer y, x, c, co, t, g, l, ky, kx, ci, acc, idx, m;
        reg signed [7:0] av, wv;
        integer ksz, cw, ch, py, px, best, v;
        begin
            lw = w; lh = h; lcin = cin; lcout = cout; lshift = shift; lrelu = relu;
            ksz = lk1 ? 1 : 3;
            taps = ksz * ksz * cin; ow = w - ksz + 1; oh = h - ksz + 1; og_n = cout / LANES;
            m = (wmag > 0) ? wmag : 128;

            // input NHWC
            for (idx = 0; idx < w * h * cin; idx = idx + 1) begin
                av = rnd_range(2 * m) - m;
                in_img[idx] = av;
                mem_wr8(IN_BASE + idx, av);
            end
            // pad the input to a word multiple (the loader reads whole words)
            for (idx = w * h * cin; idx < ((w * h * cin + 3) / 4) * 4; idx = idx + 1)
                mem_wr8(IN_BASE + idx, 8'h00);

            // weights [co][tap], packed as [group][tap][lane]
            for (co = 0; co < cout; co = co + 1)
                for (t = 0; t < taps; t = t + 1) begin
                    wv = rnd_range(2 * m) - m;
                    wref[co * taps + t] = wv;
                    g = co / LANES; l = co % LANES;
                    mem_wr8(WGT_BASE + (g * taps + t) * LANES + l, wv);
                end
            // biases
            for (co = 0; co < cout; co = co + 1) begin
                bref[co] = rnd_range(20001) - 10000;
                mem_wr32(BIAS_BASE + 4 * co, bref[co]);
            end
            // expected output NHWC
            for (y = 0; y < oh; y = y + 1)
                for (x = 0; x < ow; x = x + 1)
                    for (co = 0; co < cout; co = co + 1) begin
                        acc = bref[co];
                        for (ky = 0; ky < ksz; ky = ky + 1)
                            for (kx = 0; kx < ksz; kx = kx + 1)
                                for (ci = 0; ci < cin; ci = ci + 1)
                                    acc = acc + in_img[((y + ky) * w + (x + kx)) * cin + ci]
                                              * wref[co * taps + (ky * ksz + kx) * cin + ci];
                        conv_out[(y * ow + x) * cout + co] = quant(acc, shift, relu);
                    end
            // optional 2x2 max-pool (odd last row / column is dropped)
            if (lpool) begin
                cw = ow; ch = oh; ow = cw / 2; oh = ch / 2;
                for (y = 0; y < oh; y = y + 1)
                    for (x = 0; x < ow; x = x + 1)
                        for (co = 0; co < cout; co = co + 1) begin
                            best = -128;
                            for (py = 0; py < 2; py = py + 1)
                                for (px = 0; px < 2; px = px + 1) begin
                                    v = conv_out[((2*y + py) * cw + (2*x + px)) * cout + co];
                                    if (v > best) best = v;
                                end
                            exp_out[(y * ow + x) * cout + co] = best;
                        end
            end else begin
                for (idx = 0; idx < ow * oh * cout; idx = idx + 1)
                    exp_out[idx] = conv_out[idx];
            end
        end
    endtask

    task program_layer;
        input [31:0] outb;
        begin
            cfg_wr(R_IN,   IN_BASE);
            cfg_wr(R_WGT,  WGT_BASE);
            cfg_wr(R_BIAS, BIAS_BASE);
            cfg_wr(R_OUT,  outb);
            cfg_wr(R_DIM,  {lcout[7:0], lcin[7:0], lh[7:0], lw[7:0]});
            cfg_wr(R_QUANT, {21'd0, lk1[0], lpool[0], lrelu[0], 3'd0, lshift[4:0]});
        end
    endtask

    task compare_output;
        input [31:0] outb;
        input [8*30-1:0] tag;
        integer k, n, bad;
        begin
            n = ow * oh * lcout;
            bad = 0;
            for (k = 0; k < n; k = k + 1) begin
                checks = checks + 1;
                if (mem_rd8(outb + k) !== exp_out[k]) begin
                    bad = bad + 1; errors = errors + 1;
                    if (bad <= 5)
                        $display("[%0t] FAIL %0s: out[%0d] (y=%0d x=%0d c=%0d) got %0d expected %0d", $time, tag, k,
                                 k / (ow * lcout), (k / lcout) % ow, k % lcout,
                                 $signed(mem_rd8(outb + k)), exp_out[k]);
                end
            end
            // guard bytes around the output must still hold the fill pattern
            for (k = 1; k <= 64; k = k + 1) begin
                checks = checks + 2;
                if (mem_rd8(outb - k) !== 8'hA5) begin errors = errors + 1; $display("FAIL %0s: write before output (-%0d)", tag, k); end
                if (mem_rd8(outb + n + k - 1) !== 8'hA5) begin errors = errors + 1; $display("FAIL %0s: write after output (+%0d)", tag, k); end
            end
        end
    endtask

    // full layer: build, program, run, check
    integer cyc_l, ideal;
    reg     ok;
    task run_layer;
        input integer w, h, cin, cout, shift, relu, wmag;
        input [8*30-1:0] tag;
        begin
            mem_fill(8'hA5);
            build_layer(w, h, cin, cout, shift, relu, wmag);
            program_layer(OUT_BASE);
            cfg_wr(R_CTRL, 32'h1);
            wait_done(ok);
            cfg_rd(R_STATUS);  check(rd_data, 32'h2, tag);                 // DONE only
            compare_output(OUT_BASE, tag);
            cfg_rd(R_CYC);
            cyc_l = rd_data;
            ideal = lk1 ? w * h * cin * (cout / LANES)
                        : (w - 2) * (h - 2) * 9 * cin * (cout / LANES);
            checks = checks + 1;
            if (cyc_l < ideal) begin errors = errors + 1; $display("FAIL %0s: %0d cycles < ideal %0d", tag, cyc_l, ideal); end
            $display("     %0s: %0dx%0d cin=%0d cout=%0d -> %0d cycles (ideal %0d, %0d%% of peak)",
                     tag, w, h, cin, cout, cyc_l, ideal, (ideal * 100) / cyc_l);
            cfg_wr(R_STATUS, 32'h6);
        end
    endtask

    // configuration that must be rejected: expect DONE + ERR, nothing written
    task run_bad;
        input [31:0] in_a, wg_a, bi_a, ou_a, dim;
        input [8*30-1:0] tag;
        integer k, bad;
        begin
            mem_fill(8'hA5);
            cfg_wr(R_IN, in_a); cfg_wr(R_WGT, wg_a); cfg_wr(R_BIAS, bi_a); cfg_wr(R_OUT, ou_a);
            cfg_wr(R_DIM, dim); cfg_wr(R_QUANT, 32'h8);
            cfg_wr(R_CTRL, 32'h1);
            wait_done(ok);
            cfg_rd(R_STATUS); check(rd_data, 32'h6, tag);
            bad = 0;
            for (k = 0; k < MEM_BYTES; k = k + 1)
                if (mem_rd8(k) !== 8'hA5) bad = bad + 1;
            check(bad, 32'd0, tag);
            cfg_wr(R_STATUS, 32'h6);
            cfg_rd(R_STATUS); check(rd_data, 32'h0, tag);
        end
    endtask

    //--------------------------------------------------------------------------
    // watchdog
    //--------------------------------------------------------------------------
    initial begin
        repeat (TIMEOUT_CYCLES) @(posedge clk);
        $display("TB RESULT: FAIL (timeout)");
        $finish;
    end

    //--------------------------------------------------------------------------
    // sequence
    //--------------------------------------------------------------------------
    integer k;
    reg [31:0] info_exp;
    initial begin
        mem_fill(8'hA5);
        repeat (5) @(posedge clk);
        #1 rst_n = 1'b1;
        repeat (3) @(posedge clk);

        // ---- T0: reset values -------------------------------------------------
        $display("T0 registers");
        info_exp = {8'd1, 8'd8, 8'd8, C_LANES};
        cfg_rd(R_INFO);   check(rd_data, info_exp, "INFO");
        cfg_rd(R_STATUS); check(rd_data, 32'h0, "STATUS reset");
        cfg_rd(R_CTRL);   check(rd_data, 32'h0, "CTRL reset");
        cfg_wr(R_INFO, 32'h1); check(wr_resp, 32'd2, "INFO write -> SLVERR");
        cfg_rd(16'h40);        check(rd_resp, 32'd2, "bad offset -> SLVERR");
        cfg_wr(R_DIM, 32'h0102_0304); cfg_rd(R_DIM); check(rd_data, 32'h0102_0304, "DIM readback");
        cfg_wr(R_DIM, 32'h0);

        // ---- layers ---------------------------------------------------------------
        $display("T1 layers");
        run_layer(8,  8,  1, LANES,     8, 0, 0, "L1 1->LANES");
        run_layer(10, 10, 3, 2*LANES,   9, 1, 0, "L2 3->2*LANES relu");
        run_layer(7,  9,  2, LANES,     2, 0, 0, "L3 saturation");
        run_layer(12, 12, 4, 3*LANES,   6, 1, 0, "L4 4->3*LANES");
        run_layer(6,  6,  1, LANES,     0, 0, 0, "L4b shift 0");
        run_layer(5,  5,  8, 2*LANES,  10, 0, 0, "L4c 8 channels in");

        $display("T2 random stalls on every AXI channel");
        stall_pct = 70;
        run_layer(16, 16, 1, 2*LANES,   8, 1, 0, "L5 stalled 70%");
        run_layer(9,  9,  2, LANES,     7, 0, 0, "L5b stalled 70%");
        stall_pct = 0;

        $display("T3 big image");
        run_layer(BIG, BIG, 1, LANES,  10, 1, 0, "L6 big image");

        // ---- max-pool and 1x1 kernel ----------------------------------------------
        $display("T3b max-pool and 1x1 kernel");
        lpool = 1; lk1 = 0;
        run_layer(10, 10, 1, LANES,     8, 1, 0, "P1 pool even");
        run_layer(9,  11, 2, 2*LANES,   8, 0, 0, "P2 pool odd, signed");
        run_layer(64, 12, 1, LANES,     8, 0, 0, "P3 pool wide");
        lpool = 0; lk1 = 1;
        run_layer(6,  5,  4, 2*LANES,   7, 0, 0, "K1 1x1");
        run_layer(12, 8,  1, LANES,     5, 1, 0, "K2 1x1, one tap");
        lpool = 1; lk1 = 1;
        run_layer(8,  8,  1, LANES,     6, 0, 0, "KP1 1x1 + pool");
        stall_pct = 70;
        run_layer(11, 9,  1, 2*LANES,   6, 0, 0, "KP2 1x1 + pool, stalled");
        stall_pct = 0;
        lpool = 0; lk1 = 0;

        // ---- config lock + interrupt ---------------------------------------------
        $display("T4 config lock and interrupt");
        mem_fill(8'hA5);
        build_layer(12, 12, 2, LANES, 8, 0, 0);
        program_layer(OUT_BASE);
        cfg_wr(R_CTRL, 32'h3);                      // START + IRQ_EN
        cfg_rd(R_STATUS);
        while (!(rd_data & 32'h1)) cfg_rd(R_STATUS);                // wait for BUSY
        check(irq, 32'd0, "irq low while busy");
        cfg_wr(R_DIM, 32'h0505_0505);               // must be ignored while busy
        cfg_wr(R_OUT, 32'h0000_9000);
        cfg_wr(R_CTRL, 32'h3);                      // second START ignored (IRQ_EN kept)
        wait_done(ok);
        repeat (3) @(posedge clk);
        check(irq, 32'd1, "irq high after DONE");
        cfg_rd(R_DIM); check(rd_data, {lcout[7:0], lcin[7:0], lh[7:0], lw[7:0]}, "DIM locked");
        cfg_rd(R_STATUS); check(rd_data, 32'h2, "lock: STATUS");
        compare_output(OUT_BASE, "lock: output");
        cfg_wr(R_STATUS, 32'h2);
        repeat (2) @(posedge clk);
        check(irq, 32'd0, "irq low after W1C");
        cfg_wr(R_CTRL, 32'h0);

        // ---- bad configurations ---------------------------------------------------
        $display("T5 rejected configurations");
        run_bad(IN_BASE, WGT_BASE, BIAS_BASE, OUT_BASE, {8'd8, 8'd1, 8'd8, 8'd2},          "E1 width 2");
        run_bad(IN_BASE, WGT_BASE, BIAS_BASE, OUT_BASE, {8'd8, 8'd1, 8'd2, 8'd8},          "E2 height 2");
        run_bad(IN_BASE, WGT_BASE, BIAS_BASE, OUT_BASE, {8'd8, 8'd0, 8'd8, 8'd8},          "E3 cin 0");
        run_bad(IN_BASE, WGT_BASE, BIAS_BASE, OUT_BASE, {8'd0, 8'd1, 8'd8, 8'd8},          "E4 cout 0");
        run_bad(IN_BASE, WGT_BASE, BIAS_BASE, OUT_BASE, {C_NOTMULT, 8'd1, 8'd8, 8'd8},      "E5 cout not a multiple");
        run_bad(IN_BASE, WGT_BASE, BIAS_BASE, OUT_BASE, {C_TOOMANY, 8'd1, 8'd8, 8'd8}, "E6 too many groups");
        run_bad(IN_BASE + 1, WGT_BASE, BIAS_BASE, OUT_BASE, {C_LANES, 8'd1, 8'd8, 8'd8}, "E7 input misaligned");
        run_bad(IN_BASE, WGT_BASE + 2, BIAS_BASE, OUT_BASE, {C_LANES, 8'd1, 8'd8, 8'd8}, "E8 weights misaligned");
        run_bad(IN_BASE, WGT_BASE, BIAS_BASE + 1, OUT_BASE, {C_LANES, 8'd1, 8'd8, 8'd8}, "E9 bias misaligned");
        run_bad(IN_BASE, WGT_BASE, BIAS_BASE, OUT_BASE + 2, {C_LANES, 8'd1, 8'd8, 8'd8}, "E10 output misaligned");
        run_bad(IN_BASE, WGT_BASE, BIAS_BASE, OUT_BASE, {C_LANES, 8'd1, 8'd255, 8'd255}, "E11 input too large");
        run_bad(IN_BASE, WGT_BASE, BIAS_BASE, OUT_BASE, {C_MAXCOUT, 8'd255, 8'd3, 8'd3}, "E12 weights too large");

        // a good layer still works after all the rejected ones
        $display("T6 recovery");
        run_layer(8, 8, 1, LANES, 8, 0, 0, "L7 after errors");

        // ---- summary ----------------------------------------------------------------
        $display("----------------------------------------------");
        $display(" checks : %0d   errors : %0d", checks, errors);
        if (errors == 0) $display("TB RESULT: PASS - nexa_npu (LANES=%0d)", LANES);
        else             $display("TB RESULT: FAIL - nexa_npu (LANES=%0d)", LANES);
        $finish;
    end

endmodule
