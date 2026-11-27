//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_dma.v
//  Module      : tb_nexa_dma
//  Description : Self-checking testbench for nexa_dma.
//                The DMA AXI master is connected to a behavioural AXI4 memory
//                (256 KB, random stalls on AW/W/AR/R, error windows). The
//                register port is driven by AXI4 single-beat tasks.
//  Clock/Reset : 100 MHz clock, active-low reset
//  Version     : 1.1
//  Notes       : Scoreboard: refmem[] mirrors mem[]; after every transfer the
//                expected copy is applied to refmem[] and the WHOLE memory is
//                compared, so stray writes outside the destination are caught.
//                Protocol monitor checks every burst: word aligned, SIZE=2,
//                INCR, length <= MAX_BEATS, no 4 KB crossing, WSTRB=F, WLAST
//                on the last beat, payload stable while VALID && !READY.
//                Error windows : reads  0x0003_0000..0x0003_7FFF -> SLVERR
//                                writes 0x0003_8000..0x0003_FFFF -> SLVERR, dropped
//                Override MAX_BEATS from the vsim line: -gMAX_BEATS=4
//                This bench covers the memory-to-memory mode; the stream input
//                is tied off. The stream mode is in tb_nexa_dma_stream.v.
//                Last line printed: TB RESULT: PASS or TB RESULT: FAIL.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_dma;

    parameter MAX_BEATS      = 16;
    parameter SEED           = 1;
    parameter N_RANDOM       = 60;
    parameter TIMEOUT_CYCLES = 6000000;

    localparam [31:0] ERR_RD_BASE = 32'h0003_0000;
    localparam [31:0] ERR_WR_BASE = 32'h0003_8000;
    localparam [31:0] DST_AREA    = 32'h0001_8000;
    localparam [31:0] CFG_BASE    = 32'h2000_0000;
    localparam [15:0] R_CTRL = 16'h00, R_STATUS = 16'h04, R_SRC = 16'h08,
                      R_DST  = 16'h0C, R_LEN    = 16'h10, R_INFO = 16'h14;

    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    // ---------------- bookkeeping ----------------
    integer errors = 0;
    integer checks = 0;
    integer rseed  = SEED;
    integer cyc    = 0;
    always @(posedge clk) cyc <= cyc + 1;

    task check32;
        input [8*28-1:0] what;
        input [31:0]     got;
        input [31:0]     exp;
        begin
            checks = checks + 1;
            if (got !== exp) begin
                errors = errors + 1;
                if (errors <= 25)
                    $display("ERR  %0s: got %08x expected %08x (t=%0t)", what, got, exp, $time);
            end
        end
    endtask

    function integer rnd_range;                 // 0 .. n-1
        input integer n;
        integer r;
        begin r = $random(rseed); if (r < 0) r = -r; rnd_range = r % n; end
    endfunction

    // ---------------- DUT ----------------
    wire [3:0]  m_awid, m_arid;
    wire [31:0] m_awaddr, m_araddr, m_wdata;
    wire [7:0]  m_awlen, m_arlen;
    wire [2:0]  m_awsize, m_arsize;
    wire [1:0]  m_awburst, m_arburst;
    wire [3:0]  m_wstrb;
    wire        m_awvalid, m_wlast, m_wvalid, m_bready, m_arvalid, m_rready;
    wire        m_awready, m_wready, m_bvalid, m_arready, m_rvalid, m_rlast;
    wire [3:0]  m_bid, m_rid;
    wire [1:0]  m_bresp, m_rresp;
    wire [31:0] m_rdata;

    reg  [3:0]  c_awid = 0, c_arid = 0;
    reg  [31:0] c_awaddr = 0, c_araddr = 0, c_wdata = 0;
    reg         c_awvalid = 0, c_wvalid = 0, c_bready = 0, c_arvalid = 0, c_rready = 0;
    reg  [3:0]  c_wstrb = 0;
    wire        c_awready, c_wready, c_bvalid, c_arready, c_rvalid, c_rlast;
    wire [3:0]  c_bid, c_rid;
    wire [1:0]  c_bresp, c_rresp;
    wire [31:0] c_rdata;
    wire        irq_o;

    nexa_dma #(.ID_W(4), .MAX_BEATS(MAX_BEATS)) dut (
        .clk(clk), .rst_n(rst_n),
        .m_awid(m_awid), .m_awaddr(m_awaddr), .m_awlen(m_awlen), .m_awsize(m_awsize),
        .m_awburst(m_awburst), .m_awvalid(m_awvalid), .m_awready(m_awready),
        .m_wdata(m_wdata), .m_wstrb(m_wstrb), .m_wlast(m_wlast),
        .m_wvalid(m_wvalid), .m_wready(m_wready),
        .m_bid(m_bid), .m_bresp(m_bresp), .m_bvalid(m_bvalid), .m_bready(m_bready),
        .m_arid(m_arid), .m_araddr(m_araddr), .m_arlen(m_arlen), .m_arsize(m_arsize),
        .m_arburst(m_arburst), .m_arvalid(m_arvalid), .m_arready(m_arready),
        .m_rid(m_rid), .m_rdata(m_rdata), .m_rresp(m_rresp), .m_rlast(m_rlast),
        .m_rvalid(m_rvalid), .m_rready(m_rready),
        .c_awid(c_awid), .c_awaddr(c_awaddr), .c_awvalid(c_awvalid), .c_awready(c_awready),
        .c_wdata(c_wdata), .c_wstrb(c_wstrb), .c_wvalid(c_wvalid), .c_wready(c_wready),
        .c_bid(c_bid), .c_bresp(c_bresp), .c_bvalid(c_bvalid), .c_bready(c_bready),
        .c_arid(c_arid), .c_araddr(c_araddr), .c_arvalid(c_arvalid), .c_arready(c_arready),
        .c_rid(c_rid), .c_rdata(c_rdata), .c_rresp(c_rresp), .c_rlast(c_rlast),
        .c_rvalid(c_rvalid), .c_rready(c_rready),
        .str_tdata_i(32'd0), .str_tvalid_i(1'b0), .str_tready_o(), .str_tlast_i(1'b0),   // v1.1
        .irq_o(irq_o)
    );

    // ---------------- behavioural AXI4 memory ----------------
    reg [31:0] mem    [0:65535];                // 256 KB
    reg [31:0] refmem [0:65535];                // scoreboard copy

    integer stall_pct = 0;                      // % of cycles a ready/valid is withheld
    reg [31:0] rnd;
    always @(posedge clk) rnd <= $random(rseed);
    wire aw_ok = ((rnd[7:0]   % 100) >= stall_pct);
    wire ar_ok = ((rnd[15:8]  % 100) >= stall_pct);
    wire w_ok  = ((rnd[23:16] % 100) >= stall_pct);
    wire rv_ok = ((rnd[31:24] % 100) >= stall_pct);

    integer wr_bursts = 0, rd_bursts = 0, wr_beats = 0, rd_beats = 0, max_burst_seen = 0;

    function in_err_rd;
        input [31:0] a;
        begin in_err_rd = (a[31:16] == ERR_RD_BASE[31:16]) && !a[15]; end
    endfunction
    function in_err_wr;
        input [31:0] a;
        begin in_err_wr = (a[31:16] == ERR_WR_BASE[31:16]) && a[15]; end
    endfunction

    // protocol check at address handshake
    task check_burst_rules;
        input [8*4-1:0]  kind;
        input [31:0]     addr;
        input [7:0]      len;
        input [2:0]      size;
        input [1:0]      burst;
        begin
            checks = checks + 1;
            if (addr[1:0] != 2'b00)  begin errors = errors + 1; $display("ERR  %0s addr %08x not word aligned", kind, addr); end
            if (size != 3'b010)      begin errors = errors + 1; $display("ERR  %0s size %0d != 2", kind, size); end
            if (burst != 2'b01)      begin errors = errors + 1; $display("ERR  %0s burst type %0d != INCR", kind, burst); end
            if (len + 1 > MAX_BEATS) begin errors = errors + 1; $display("ERR  %0s burst %0d beats > MAX_BEATS", kind, len + 1); end
            if (addr[11:0] + (len + 1) * 4 > 4096) begin
                errors = errors + 1; $display("ERR  %0s burst crosses 4KB: addr %08x beats %0d", kind, addr, len + 1);
            end
            if (len + 1 > max_burst_seen) max_burst_seen = len + 1;
        end
    endtask

    // ---- write channel ----
    reg        w_act, b_pend, w_err;
    reg [31:0] w_addr;
    reg [7:0]  w_left;
    reg [3:0]  w_id;
    assign m_awready = !w_act && !b_pend && aw_ok;
    assign m_wready  = w_act && w_ok;
    assign m_bvalid  = b_pend;
    assign m_bid     = w_id;
    assign m_bresp   = w_err ? 2'b10 : 2'b00;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            w_act <= 1'b0; b_pend <= 1'b0; w_err <= 1'b0; w_addr <= 32'd0; w_left <= 8'd0; w_id <= 4'd0;
        end else begin
            if (m_awvalid && m_awready) begin
                w_act <= 1'b1; w_addr <= m_awaddr; w_left <= m_awlen; w_id <= m_awid;
                w_err <= in_err_wr(m_awaddr);
                wr_bursts = wr_bursts + 1;
                check_burst_rules("AW", m_awaddr, m_awlen, m_awsize, m_awburst);
            end
            if (m_wvalid && m_wready) begin
                if (!w_err) mem[w_addr[17:2]] <= m_wdata;
                w_addr <= w_addr + 32'd4;
                wr_beats = wr_beats + 1;
                checks = checks + 2;
                if (m_wstrb !== 4'hF) begin errors = errors + 1; $display("ERR  WSTRB %b != F", m_wstrb); end
                if (m_wlast !== (w_left == 8'd0)) begin errors = errors + 1; $display("ERR  WLAST wrong (left=%0d)", w_left); end
                if (w_left == 8'd0) begin w_act <= 1'b0; b_pend <= 1'b1; end
                else w_left <= w_left - 8'd1;
            end
            if (m_bvalid && m_bready) b_pend <= 1'b0;
        end
    end

    // ---- read channel ----
    reg        r_act, rvalid_q, r_err;
    reg [31:0] r_addr;
    reg [7:0]  r_left;
    reg [3:0]  r_id;
    assign m_arready = !r_act && ar_ok;
    assign m_rvalid  = rvalid_q;
    assign m_rdata   = mem[r_addr[17:2]];
    assign m_rid     = r_id;
    assign m_rresp   = r_err ? 2'b10 : 2'b00;
    assign m_rlast   = (r_left == 8'd0);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            r_act <= 1'b0; rvalid_q <= 1'b0; r_err <= 1'b0; r_addr <= 32'd0; r_left <= 8'd0; r_id <= 4'd0;
        end else begin
            if (m_arvalid && m_arready) begin
                r_act <= 1'b1; r_addr <= m_araddr; r_left <= m_arlen; r_id <= m_arid;
                r_err <= in_err_rd(m_araddr);
                rd_bursts = rd_bursts + 1;
                check_burst_rules("AR", m_araddr, m_arlen, m_arsize, m_arburst);
            end
            if (r_act && !rvalid_q && rv_ok) rvalid_q <= 1'b1;
            if (rvalid_q && m_rready) begin
                rvalid_q <= 1'b0;
                r_addr   <= r_addr + 32'd4;
                rd_beats = rd_beats + 1;
                if (r_left == 8'd0) r_act <= 1'b0; else r_left <= r_left - 8'd1;
            end
        end
    end

    // ---- stability monitor: payload must hold while VALID && !READY ----
    reg        p_awv, p_awr, p_arv, p_arr, p_wv, p_wr;
    reg [31:0] p_awa, p_ara, p_wd;
    reg [7:0]  p_awl, p_arl;
    always @(posedge clk) if (rst_n) begin
        if (p_awv && !p_awr && (!m_awvalid || m_awaddr !== p_awa || m_awlen !== p_awl)) begin
            errors = errors + 1; $display("ERR  AW changed while waiting for AWREADY");
        end
        if (p_arv && !p_arr && (!m_arvalid || m_araddr !== p_ara || m_arlen !== p_arl)) begin
            errors = errors + 1; $display("ERR  AR changed while waiting for ARREADY");
        end
        if (p_wv && !p_wr && (!m_wvalid || m_wdata !== p_wd)) begin
            errors = errors + 1; $display("ERR  W changed while waiting for WREADY");
        end
        p_awv <= m_awvalid; p_awr <= m_awready; p_awa <= m_awaddr; p_awl <= m_awlen;
        p_arv <= m_arvalid; p_arr <= m_arready; p_ara <= m_araddr; p_arl <= m_arlen;
        p_wv  <= m_wvalid;  p_wr  <= m_wready;  p_wd  <= m_wdata;
    end else begin                              // in reset: forget the previous cycle
        p_awv <= 1'b0; p_arv <= 1'b0; p_wv <= 1'b0;
    end

    // ---------------- register-port master tasks ----------------
    task cfg_wr;
        input  [15:0] off;
        input  [31:0] data;
        input  [3:0]  strb;
        output [1:0]  resp;
        reg aw_d, w_d;
        begin
            aw_d = 1'b0; w_d = 1'b0;
            @(posedge clk); #1;
            c_awid = 4'h1; c_awaddr = CFG_BASE | off; c_awvalid = 1'b1;
            c_wdata = data; c_wstrb = strb; c_wvalid = 1'b1;
            while (!(aw_d && w_d)) begin
                @(posedge clk);
                if (c_awvalid && c_awready) aw_d = 1'b1;
                if (c_wvalid  && c_wready)  w_d  = 1'b1;
                #1;
                if (aw_d) c_awvalid = 1'b0;
                if (w_d)  c_wvalid  = 1'b0;
            end
            c_bready = 1'b1;
            @(posedge clk); while (!c_bvalid) @(posedge clk);
            resp = c_bresp;
            check32("cfg bid", {28'd0, c_bid}, 32'h1);
            #1 c_bready = 1'b0;
        end
    endtask

    task cfg_rd;
        input  [15:0] off;
        output [31:0] data;
        output [1:0]  resp;
        begin
            @(posedge clk); #1;
            c_arid = 4'h2; c_araddr = CFG_BASE | off; c_arvalid = 1'b1;
            @(posedge clk); while (!c_arready) @(posedge clk);
            #1 c_arvalid = 1'b0; c_rready = 1'b1;
            @(posedge clk); while (!c_rvalid) @(posedge clk);
            data = c_rdata; resp = c_rresp;
            check32("cfg rid",   {28'd0, c_rid}, 32'h2);
            check32("cfg rlast", {31'd0, c_rlast}, 32'h1);
            #1 c_rready = 1'b0;
        end
    endtask

    reg [1:0]  rsp;
    reg [31:0] rdv;
    integer    i, j, n;

    task expect_reg;                            // read register, compare data, expect OKAY
        input [15:0] off; input [31:0] exp_d;
        begin cfg_rd(off, rdv, rsp); check32("reg data", rdv, exp_d); check32("reg resp", {30'd0, rsp}, 32'd0); end
    endtask

    task put_reg;                               // write register, expect OKAY
        input [15:0] off; input [31:0] data;
        begin cfg_wr(off, data, 4'hF, rsp); check32("reg wr resp", {30'd0, rsp}, 32'd0); end
    endtask

    // ---------------- memory helpers ----------------
    task fill_rand;                             // random words in mem + refmem
        input [31:0] base; input integer words;
        integer k; reg [31:0] v;
        begin
            for (k = 0; k < words; k = k + 1) begin
                v = $random(rseed);
                mem   [(base >> 2) + k] = v;
                refmem[(base >> 2) + k] = v;
            end
        end
    endtask

    task resync;                                // refmem := mem (after a reset in the middle of a copy)
        integer k;
        begin for (k = 0; k < 65536; k = k + 1) refmem[k] = mem[k]; end
    endtask

    task expect_copy;                           // apply the expected copy to refmem
        input [31:0] src; input [31:0] dst; input integer words;
        integer k;
        begin for (k = 0; k < words; k = k + 1) refmem[(dst >> 2) + k] = refmem[(src >> 2) + k]; end
    endtask

    task compare_all;                           // whole-memory scoreboard
        integer k, bad;
        begin
            bad = 0;
            for (k = 0; k < 65536; k = k + 1) begin
                checks = checks + 1;
                if (mem[k] !== refmem[k]) begin
                    bad = bad + 1; errors = errors + 1;
                    if (bad <= 5) $display("ERR  mem[%05x] (addr %08x) = %08x expected %08x", k, k*4, mem[k], refmem[k]);
                end
            end
            if (bad > 5) $display("ERR  ... %0d memory words differ in total", bad);
        end
    endtask

    // ---------------- DMA operations ----------------
    task dma_start;
        input [31:0] src; input [31:0] dst; input [31:0] len; input irq_en;
        begin
            put_reg(R_SRC, src); put_reg(R_DST, dst); put_reg(R_LEN, len);
            put_reg(R_CTRL, {30'd0, irq_en, 1'b1});
        end
    endtask

    task wait_done;                             // poll STATUS until DONE; st = last STATUS
        input  integer limit;
        output [31:0]  st;
        output         ok;
        integer t0;
        begin
            t0 = cyc; ok = 1'b0; st = 32'd0;
            while (!ok && (cyc - t0) < limit) begin
                cfg_rd(R_STATUS, st, rsp);
                if (st[1]) ok = 1'b1;
            end
            if (!ok) begin errors = errors + 1; $display("ERR  DMA did not finish within %0d cycles", limit); end
        end
    endtask

    reg [31:0] st;
    reg        dn;
    integer    c0, rb0, wb0, rbt0, wbt0;

    // full copy with checks; expect OK (STATUS = DONE only)
    task copy_ok;
        input [31:0] src; input [31:0] dst; input integer words; input irq_en;
        begin
            rb0 = rd_beats; wb0 = wr_beats; rbt0 = rd_bursts; wbt0 = wr_bursts; c0 = cyc;
            dma_start(src, dst, words * 4, irq_en);
            wait_done(400000, st, dn);
            check32("status after copy", st, 32'h0000_0002);
            check32("rd beats", rd_beats - rb0, words);
            check32("wr beats", wr_beats - wb0, words);
            check32("rd bursts == wr bursts", rd_bursts - rbt0, wr_bursts - wbt0);
            checks = checks + 1;
            if ((rd_bursts - rbt0) < ((words + MAX_BEATS - 1) / MAX_BEATS)) begin
                errors = errors + 1; $display("ERR  too few bursts: %0d for %0d words", rd_bursts - rbt0, words);
            end
            put_reg(R_STATUS, 32'h6);
            expect_reg(R_STATUS, 32'h0);
            expect_copy(src, dst, words);
            compare_all;
        end
    endtask

    task reset_dut;
        begin
            #3 rst_n = 1'b0;
            repeat (3) @(posedge clk);
            #1 rst_n = 1'b1;
            repeat (3) @(posedge clk);
        end
    endtask

    reg [31:0] s_a, d_a;
    integer    w_n;

    // ---------------- sequence ----------------
    initial begin
        for (i = 0; i < 65536; i = i + 1) begin mem[i] = 32'd0; refmem[i] = 32'd0; end
        p_awv = 0; p_awr = 0; p_arv = 0; p_arr = 0; p_wv = 0; p_wr = 0;
        p_awa = 0; p_ara = 0; p_wd = 0; p_awl = 0; p_arl = 0;
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        repeat (3) @(posedge clk);

        // ---- T0: reset values, invalid registers ----
        $display("T0 reset values");
        expect_reg(R_CTRL,   32'h0);
        expect_reg(R_STATUS, 32'h0);
        expect_reg(R_SRC,    32'h0);
        expect_reg(R_DST,    32'h0);
        expect_reg(R_LEN,    32'h0);
        expect_reg(R_INFO,   MAX_BEATS);
        check32("irq idle", {31'd0, irq_o}, 32'h0);
        // v1.1: 0x18 is the XFER register (RO); the first undefined offset is 0x1C
        cfg_rd(16'h18, rdv, rsp);              check32("XFER read okay",      {30'd0, rsp}, 32'd0);
        check32("XFER reset value", rdv, 32'h0);
        cfg_wr(16'h18, 32'h1, 4'hF, rsp);      check32("XFER write (RO)",     {30'd0, rsp}, 32'd2);
        cfg_rd(16'h1C, rdv, rsp);              check32("undefined reg read",  {30'd0, rsp}, 32'd2);
        cfg_wr(16'h1C, 32'h1, 4'hF, rsp);      check32("undefined reg write", {30'd0, rsp}, 32'd2);
        cfg_wr(R_INFO, 32'h1, 4'hF, rsp);      check32("INFO write",          {30'd0, rsp}, 32'd2);
        expect_reg(R_INFO, MAX_BEATS);

        // ---- T1: register read/write, byte strobes ----
        $display("T1 registers");
        put_reg(R_SRC, 32'h1234_5678); expect_reg(R_SRC, 32'h1234_5678);
        put_reg(R_DST, 32'h8765_4320); expect_reg(R_DST, 32'h8765_4320);
        put_reg(R_LEN, 32'h0000_0040); expect_reg(R_LEN, 32'h0000_0040);
        put_reg(R_SRC, 32'h0);
        cfg_wr(R_SRC, 32'hFFFF_FFFF, 4'b0010, rsp); expect_reg(R_SRC, 32'h0000_FF00);
        cfg_wr(R_SRC, 32'hAABB_CCDD, 4'b1001, rsp); expect_reg(R_SRC, 32'hAA00_FFDD);
        put_reg(R_CTRL, 32'h2); expect_reg(R_CTRL, 32'h2);                 // IRQ_EN only, no START
        put_reg(R_CTRL, 32'h0); expect_reg(R_CTRL, 32'h0);
        expect_reg(R_STATUS, 32'h0);                                        // nothing started
        put_reg(R_SRC, 0); put_reg(R_DST, 0); put_reg(R_LEN, 0);

        // ---- T2: directed copies (burst edge cases, 4 KB crossings) ----
        $display("T2 directed copies");
        fill_rand(32'h0000_0000, 32'h4000);          // sources  0x00000..0x0FFFF
        fill_rand(DST_AREA,      32'h4000);          // destinations (random, so overruns show)
        copy_ok(32'h0000_0000, DST_AREA + 32'h0000, 1, 0);
        copy_ok(32'h0000_0100, DST_AREA + 32'h0100, 2, 0);
        copy_ok(32'h0000_0FFC, DST_AREA + 32'h0200, 2, 0);                  // src crosses 4 KB after 1 word
        copy_ok(32'h0000_0200, DST_AREA + 32'h0FFC, 2, 0);                  // dst crosses 4 KB after 1 word
        copy_ok(32'h0000_0FF0, DST_AREA + 32'h1FF8, 40, 0);                 // both cross
        copy_ok(32'h0000_0010, DST_AREA + 32'h2010, MAX_BEATS,     0);      // exactly one burst
        copy_ok(32'h0000_0010, DST_AREA + 32'h2010, MAX_BEATS + 1, 0);      // one burst + 1 word
        copy_ok(32'h0000_0010, DST_AREA + 32'h2010, (MAX_BEATS > 1) ? MAX_BEATS - 1 : 1, 0);
        copy_ok(32'h0000_1000, DST_AREA + 32'h3000, 1024, 0);               // 4 KB aligned
        copy_ok(32'h0000_0F00, DST_AREA + 32'h4100, 512, 0);
        copy_ok(32'h0000_2000, DST_AREA + 32'h6000, 4096, 0);               // 16 KB
        $display("     16 KB copy: %0d cycles (%0d bursts so far, max burst seen %0d beats)", cyc - c0, wr_bursts, max_burst_seen);

        // ---- T3: bad configuration -> DONE + ERR, nothing moves ----
        $display("T3 bad configuration");
        for (i = 0; i < 6; i = i + 1) begin
            wb0 = wr_beats; rb0 = rd_beats;
            case (i)
                0: dma_start(32'h0000_0000, DST_AREA, 32'd0,  0);           // len = 0
                1: dma_start(32'h0000_0000, DST_AREA, 32'd3,  0);           // len not multiple of 4
                2: dma_start(32'h0000_0000, DST_AREA, 32'd10, 0);
                3: dma_start(32'h0000_0001, DST_AREA, 32'd16, 0);           // src unaligned
                4: dma_start(32'h0000_0000, DST_AREA + 2, 32'd16, 0);       // dst unaligned
                5: dma_start(32'h0000_0002, DST_AREA + 1, 32'd16, 0);
            endcase
            wait_done(2000, st, dn);
            check32("bad cfg status", st, 32'h0000_0006);                    // DONE + ERR, not busy
            check32("bad cfg: no reads",  rd_beats - rb0, 0);
            check32("bad cfg: no writes", wr_beats - wb0, 0);
            put_reg(R_STATUS, 32'h4);  expect_reg(R_STATUS, 32'h2);          // W1C clears ERR only
            put_reg(R_STATUS, 32'h2);  expect_reg(R_STATUS, 32'h0);
        end
        compare_all;

        // ---- T4: interrupt ----
        $display("T4 interrupt");
        put_reg(R_STATUS, 32'h6);
        copy_ok(32'h0000_0000, DST_AREA, 8, 0);                              // IRQ_EN = 0 -> never asserted
        dma_start(32'h0000_0040, DST_AREA + 32'h40, 32 * 4, 0);          // LEN is in bytes
        wait_done(100000, st, dn);
        check32("irq stays low (IRQ_EN=0)", {31'd0, irq_o}, 32'h0);
        put_reg(R_STATUS, 32'h6); expect_copy(32'h0000_0040, DST_AREA + 32'h40, 32); compare_all;

        dma_start(32'h0000_0080, DST_AREA + 32'h80, 64 * 4, 1);              // IRQ_EN = 1
        check32("irq low while busy", {31'd0, irq_o}, 32'h0);
        wait_done(100000, st, dn);
        check32("irq high after DONE", {31'd0, irq_o}, 32'h1);
        repeat (20) @(posedge clk);
        check32("irq holds", {31'd0, irq_o}, 32'h1);
        put_reg(R_STATUS, 32'h2);
        check32("irq low after W1C DONE", {31'd0, irq_o}, 32'h0);
        expect_copy(32'h0000_0080, DST_AREA + 32'h80, 64); compare_all;

        dma_start(32'h0000_0000, DST_AREA, 32'd0, 1);                        // error also raises irq
        wait_done(2000, st, dn);
        check32("irq high on ERR", {31'd0, irq_o}, 32'h1);
        put_reg(R_STATUS, 32'h2);
        check32("irq still high (ERR set)", {31'd0, irq_o}, 32'h1);
        put_reg(R_STATUS, 32'h4);
        check32("irq low after W1C ERR", {31'd0, irq_o}, 32'h0);
        put_reg(R_CTRL, 32'h0);

        // ---- T5: registers locked while BUSY, START while BUSY ignored ----
        $display("T5 lock while busy");
        stall_pct = 60;
        rb0 = rd_beats; wb0 = wr_beats;
        dma_start(32'h0000_1000, DST_AREA + 32'h8000, 4096, 0);
        st = 0;
        while (!st[0]) cfg_rd(R_STATUS, st, rsp);                           // wait for BUSY
        put_reg(R_SRC, 32'h0000_3330);
        put_reg(R_DST, 32'h0001_C000);
        put_reg(R_LEN, 32'h0000_0008);
        put_reg(R_CTRL, 32'h1);                                              // second START
        wait_done(800000, st, dn);
        check32("lock: status",  st, 32'h2);
        expect_reg(R_SRC, 32'h0000_1000);
        expect_reg(R_DST, DST_AREA + 32'h8000);
        expect_reg(R_LEN, 32'd4096);
        repeat (50) @(posedge clk);
        check32("lock: only one run (rd)", rd_beats - rb0, 1024);
        check32("lock: only one run (wr)", wr_beats - wb0, 1024);
        put_reg(R_STATUS, 32'h6);
        expect_reg(R_STATUS, 32'h0);
        expect_copy(32'h0000_1000, DST_AREA + 32'h8000, 1024);
        compare_all;
        stall_pct = 0;

        // ---- T6: read error -> stops after the current burst, ERR set ----
        $display("T6 read error (SLVERR on R)");
        fill_rand(ERR_RD_BASE, 256);
        rbt0 = rd_bursts; wbt0 = wr_bursts;
        dma_start(ERR_RD_BASE, DST_AREA + 32'h9000, 4 * 3 * MAX_BEATS, 0);
        wait_done(100000, st, dn);
        check32("rd err status", st, 32'h0000_0006);
        check32("rd err: 1 read burst",  rd_bursts - rbt0, 1);
        check32("rd err: 1 write burst", wr_bursts - wbt0, 1);
        expect_copy(ERR_RD_BASE, DST_AREA + 32'h9000, MAX_BEATS);             // first burst still lands
        compare_all;
        put_reg(R_STATUS, 32'h6);
        copy_ok(32'h0000_0000, DST_AREA + 32'hA000, 24, 0);                   // DMA still usable afterwards

        // ---- T7: write error -> stops after the current burst, ERR set ----
        $display("T7 write error (SLVERR on B)");
        rbt0 = rd_bursts; wbt0 = wr_bursts;
        dma_start(32'h0000_0000, ERR_WR_BASE, 4 * 3 * MAX_BEATS, 0);
        wait_done(100000, st, dn);
        check32("wr err status", st, 32'h0000_0006);
        check32("wr err: 1 read burst",  rd_bursts - rbt0, 1);
        check32("wr err: 1 write burst", wr_bursts - wbt0, 1);
        compare_all;                                                           // dropped write: memory unchanged
        put_reg(R_STATUS, 32'h6);
        copy_ok(32'h0000_0000, DST_AREA + 32'hB000, 24, 0);

        // ---- T8: reset in the middle of a transfer ----
        $display("T8 reset during transfer");
        stall_pct = 60;
        put_reg(R_CTRL, 32'h2);
        dma_start(32'h0000_1000, DST_AREA + 32'hC000, 4096, 1);
        repeat (40) @(posedge clk);
        reset_dut;
        stall_pct = 0;
        expect_reg(R_CTRL,   32'h0);
        expect_reg(R_STATUS, 32'h0);
        expect_reg(R_SRC,    32'h0);
        expect_reg(R_DST,    32'h0);
        expect_reg(R_LEN,    32'h0);
        check32("irq low after reset", {31'd0, irq_o}, 32'h0);
        resync;
        copy_ok(32'h0000_0400, DST_AREA + 32'hD000, 100, 0);

        // ---- T9: random transfers with random stalls ----
        $display("T9 random transfers (%0d)", N_RANDOM);
        for (n = 0; n < N_RANDOM; n = n + 1) begin
            case (rnd_range(4))
                0: w_n = 1 + rnd_range(8);
                1: w_n = 1 + rnd_range(40);
                2: w_n = 1 + rnd_range(300);
                default: w_n = 1 + rnd_range(1200);
            endcase
            s_a = rnd_range(32'h4000 - w_n) * 4;                              // 0x00000..0x0FFFF
            d_a = DST_AREA + rnd_range(32'h5000 - w_n) * 4;                   // 0x18000..0x2BFFF
            case (rnd_range(3)) 0: stall_pct = 0; 1: stall_pct = 25; default: stall_pct = 60; endcase
            copy_ok(s_a, d_a, w_n, rnd_range(2));
            put_reg(R_CTRL, 32'h0);
        end
        stall_pct = 0;

        repeat (10) @(posedge clk);
        if (errors == 0) $display("TB RESULT: PASS - nexa_dma (MAX_BEATS=%0d), %0d checks", MAX_BEATS, checks);
        else             $display("TB RESULT: FAIL - nexa_dma (MAX_BEATS=%0d), %0d errors in %0d checks", MAX_BEATS, errors, checks);
        $finish;
    end

    initial begin
        repeat (TIMEOUT_CYCLES) @(posedge clk);
        $display("TB RESULT: FAIL - timeout (%0d cycles), %0d errors so far", TIMEOUT_CYCLES, errors);
        $finish;
    end

endmodule
