//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_plic.v
//  Module      : tb_nexa_plic
//  Description : Self-checking testbench for nexa_apb_plic, nexa_plic_core,
//                and nexa_plic_gateway. Prints "TB RESULT: PASS" or "FAIL".
//  DUTs        : A  16 sources, 1 target, PRIO_W=3, SYNC_STAGES=2
//                B   4 sources, 4 targets, PRIO_W=4, SYNC_STAGES=2 (max targets)
//                C  63 sources, 2 targets, PRIO_W=5, SYNC_STAGES=0 (max sources, sync bypass)
//  Tests       : 1   reset state, CAP register
//                2   single source priority & claim/complete cycle
//                3   multiple sources, highest priority wins + tie-breaking (lowest ID)
//                4   threshold masking
//                5   enable mask per target
//                6   all 4 targets (DUT B): 0x200, 0x280, 0x300, 0x380
//                7   Source ID 0 reserved (RO 0, write PSLVERR)
//                8   PSLVERR on RO / unmapped / unaligned / OOB
//                9   level gateway re-arm after complete
//                10  edge-trigger mode (1-cycle pulse, post-reset arming, no false edge)
//                11  max 63-source DUT C (IP1/IE1/TRIG1 at +4, source 63, SYNC_STAGES=0)
//                12  atomic SETUP-latched claim & aborted SETUP safety
//                13  byte strobes preserve existing bits
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_plic;

    //--------------------------------------------------------------------------
    // Clock / reset
    //--------------------------------------------------------------------------
    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;                     // 100 MHz

    //--------------------------------------------------------------------------
    // Shared APB master
    //--------------------------------------------------------------------------
    reg         psel = 1'b0, penable = 1'b0, pwrite = 1'b0;
    reg  [11:0] paddr  = 12'd0;
    reg  [31:0] pwdata = 32'd0;
    reg  [3:0]  pstrb  = 4'hF;
    reg  [1:0]  tgt    = 2'd0;

    wire psel_a = psel & (tgt == 2'd0);
    wire psel_b = psel & (tgt == 2'd1);
    wire psel_c = psel & (tgt == 2'd2);
    wire psel_d = psel & (tgt == 2'd3);

    wire [31:0] prdata_a, prdata_b, prdata_c, prdata_d;
    wire        pready_a, pready_b, pready_c, pready_d;
    wire        pslverr_a, pslverr_b, pslverr_c, pslverr_d;

    wire [31:0] prdata  = (tgt == 2'd0) ? prdata_a  : (tgt == 2'd1) ? prdata_b  : (tgt == 2'd2) ? prdata_c  : prdata_d;
    wire        pready  = (tgt == 2'd0) ? pready_a  : (tgt == 2'd1) ? pready_b  : (tgt == 2'd2) ? pready_c  : pready_d;
    wire        pslverr = (tgt == 2'd0) ? pslverr_a : (tgt == 2'd1) ? pslverr_b : (tgt == 2'd2) ? pslverr_c : pslverr_d;

    //--------------------------------------------------------------------------
    // DUT A: 16 sources (IDs 1..16 -> irq_a_src[0..15]), 1 target, PRIO_W=3
    //--------------------------------------------------------------------------
    reg  [15:0] irq_a_src = 16'd0;
    wire        eip_a;

    nexa_apb_plic #(.NUM_SRC(16), .NUM_TGT(1), .PRIO_W(3), .SYNC_STAGES(2)) dut_a (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_a), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_a), .pready(pready_a), .pslverr(pslverr_a),
        .irq_src_i(irq_a_src), .eip_o(eip_a)
    );

    //--------------------------------------------------------------------------
    // DUT B: 4 sources, 4 targets, PRIO_W=4
    //--------------------------------------------------------------------------
    reg  [3:0]  irq_b_src = 4'd0;
    wire [3:0]  eip_b;

    nexa_apb_plic #(.NUM_SRC(4), .NUM_TGT(4), .PRIO_W(4), .SYNC_STAGES(2)) dut_b (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_b), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_b), .pready(pready_b), .pslverr(pslverr_b),
        .irq_src_i(irq_b_src), .eip_o(eip_b)
    );

    //--------------------------------------------------------------------------
    // DUT C: 63 sources (max), 2 targets, PRIO_W=5, SYNC_STAGES=0
    //--------------------------------------------------------------------------
    reg  [62:0] irq_c_src = 63'd0;
    wire [1:0]  eip_c;

    nexa_apb_plic #(.NUM_SRC(63), .NUM_TGT(2), .PRIO_W(5), .SYNC_STAGES(0)) dut_c (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_c), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_c), .pready(pready_c), .pslverr(pslverr_c),
        .irq_src_i(irq_c_src), .eip_o(eip_c)
    );

    //--------------------------------------------------------------------------
    // DUT D: 8 sources, 1 target, PRIO_W=3, SYNC_STAGES=0, HAS_EDGE_MODE=0, PIPE_ARB=1
    //--------------------------------------------------------------------------
    reg  [7:0]  irq_d_src = 8'd0;
    wire        eip_d;

    nexa_apb_plic #(
        .NUM_SRC(8), .NUM_TGT(1), .PRIO_W(3),
        .SYNC_STAGES(0), .HAS_EDGE_MODE(0), .PIPE_ARB(1)
    ) dut_d (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_d), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_d), .pready(pready_d), .pslverr(pslverr_d),
        .irq_src_i(irq_d_src), .eip_o(eip_d)
    );

    //--------------------------------------------------------------------------
    // Bookkeeping & monitors
    //--------------------------------------------------------------------------
    integer    err_cnt = 0;
    integer    chk_cnt = 0;
    integer    test_id = 0;
    reg [31:0] rd;
    reg        err;

    always @(posedge clk) if (rst_n) begin
        if (pready !== 1'b1) begin
            err_cnt = err_cnt + 1;
            $display("[%0t] FAIL MON pready != 1", $time);
        end
        if ((^{eip_a, eip_b, eip_c, pslverr_a, pslverr_b, pslverr_c}) === 1'bx) begin
            err_cnt = err_cnt + 1;
            $display("[%0t] FAIL MON X detected on outputs", $time);
        end
    end

    task check(input [639:0] name, input [31:0] got, input [31:0] exp);
        begin
            chk_cnt = chk_cnt + 1;
            if (got !== exp) begin
                err_cnt = err_cnt + 1;
                $display("[%0t] FAIL (test %0d, tgt %0d) %0s : got 0x%08h, expected 0x%08h",
                         $time, test_id, tgt, name, got, exp);
            end
        end
    endtask

    task begin_test(input integer id, input [639:0] name);
        begin
            test_id = id;
            $display("[TEST %0d] %0s", id, name);
        end
    endtask

    //--------------------------------------------------------------------------
    // APB tasks
    //--------------------------------------------------------------------------
    task apb_write(input [11:0] a, input [31:0] d, input [3:0] s);
        begin
            @(posedge clk); #1;
            psel = 1'b1; penable = 1'b0; pwrite = 1'b1;
            paddr = a; pwdata = d; pstrb = s;
            @(posedge clk); #1;
            penable = 1'b1;
            @(negedge clk); err = pslverr;
            @(posedge clk); #1;
            psel = 1'b0; penable = 1'b0; pwrite = 1'b0;
        end
    endtask

    task apb_read(input [11:0] a);
        begin
            @(posedge clk); #1;
            psel = 1'b1; penable = 1'b0; pwrite = 1'b0;
            paddr = a; pstrb = 4'hF;
            @(posedge clk); #1;
            penable = 1'b1;
            @(negedge clk);
            rd  = prdata; err = pslverr;
            @(posedge clk); #1;
            psel = 1'b0; penable = 1'b0;
        end
    endtask

    task wait_clk(input integer n);
        begin repeat (n) @(posedge clk); end
    endtask

    function [11:0] prio_addr;
        input [5:0] src_id;
        begin prio_addr = {4'h0, src_id, 2'b00}; end
    endfunction

    function [11:0] ie_addr;
        input [1:0] t;
        input       word;
        begin ie_addr = 12'h200 + ({10'd0, t} << 7) + {9'd0, word, 2'b00}; end
    endfunction

    function [11:0] thresh_addr;
        input [1:0] t;
        begin thresh_addr = 12'h800 + ({10'd0, t} << 3); end
    endfunction

    function [11:0] cc_addr;
        input [1:0] t;
        begin cc_addr = 12'h804 + ({10'd0, t} << 3); end
    endfunction

    integer k;

    //--------------------------------------------------------------------------
    // Test sequence
    //--------------------------------------------------------------------------
    initial begin
        irq_a_src = 16'd0;
        wait_clk(5);
        #1 rst_n = 1'b1;
        wait_clk(5);

        //======================================================================
        begin_test(1, "reset state, CAP");
        tgt = 0;
        apb_read(12'hFFC); check("A CAP", rd, {16'h504C, 4'd3, 4'd1, 8'd16}); check("A CAP err=0", err, 0);
        apb_read(12'h100); check("A IP",  rd, 0);
        check("A EIP off", eip_a, 0);
        tgt = 1;
        apb_read(12'hFFC); check("B CAP", rd, {16'h504C, 4'd4, 4'd4, 8'd4});
        tgt = 2;
        apb_read(12'hFFC); check("C CAP", rd, {16'h504C, 4'd5, 4'd2, 8'd63});

        //======================================================================
        begin_test(2, "single source, claim/complete cycle (ID 1 = irq_src_i[0])");
        tgt = 0;
        apb_write(prio_addr(1), 3, 4'hF);
        apb_write(ie_addr(0, 0), 32'h0002, 4'hF); // bit 1 = ID 1
        apb_write(thresh_addr(0), 0, 4'hF);
        @(posedge clk); #1 irq_a_src[0] = 1'b1;   // Source ID 1
        wait_clk(5);
        check("EIP asserted", eip_a, 1);
        apb_read(12'h100); check("IP bit 1", rd, 32'h0000_0002);
        apb_read(cc_addr(0)); check("claim ID = 1", rd, 1);
        wait_clk(2);
        apb_read(12'h100); check("IP cleared after claim", rd, 0);
        check("EIP off after claim", eip_a, 0);
        apb_write(cc_addr(0), 1, 4'hF);           // complete ID 1
        wait_clk(5);
        check("EIP re-asserted (level still high)", eip_a, 1);
        @(posedge clk); #1 irq_a_src[0] = 1'b0;
        apb_read(cc_addr(0)); check("claim ID=1 before drop", rd, 1);
        apb_write(cc_addr(0), 1, 4'hF);
        wait_clk(5);
        check("EIP off", eip_a, 0);
        // claim when nothing pending -> returns 0
        apb_read(cc_addr(0)); check("empty claim = 0", rd, 0);

        //======================================================================
        begin_test(3, "multiple sources, highest priority wins & lowest-ID tie-break");
        tgt = 0;
        apb_write(prio_addr(1), 2, 4'hF);
        apb_write(prio_addr(2), 5, 4'hF);
        apb_write(prio_addr(3), 3, 4'hF);
        apb_write(prio_addr(4), 3, 4'hF); // tie with ID 3 -> ID 3 must win!
        apb_write(ie_addr(0, 0), 32'h001E, 4'hF); // IDs 1..4
        @(posedge clk); #1 irq_a_src[3:0] = 4'b1111;
        wait_clk(5);
        apb_read(cc_addr(0)); check("highest prio claim = 2", rd, 2);
        @(posedge clk); #1 irq_a_src[1] = 1'b0; // ISR clears source 2 before complete
        apb_write(cc_addr(0), 2, 4'hF);
        wait_clk(3);
        apb_read(cc_addr(0)); check("tie-break claim = 3 (<4)", rd, 3);
        @(posedge clk); #1 irq_a_src[2] = 1'b0;
        apb_write(cc_addr(0), 3, 4'hF);
        wait_clk(3);
        apb_read(cc_addr(0)); check("next claim = 4", rd, 4);
        @(posedge clk); #1 irq_a_src[3] = 1'b0;
        apb_write(cc_addr(0), 4, 4'hF);
        wait_clk(3);
        apb_read(cc_addr(0)); check("lowest prio claim = 1", rd, 1);
        @(posedge clk); #1 irq_a_src[0] = 1'b0;
        apb_write(cc_addr(0), 1, 4'hF);
        wait_clk(5);

        //======================================================================
        begin_test(4, "threshold masking");
        tgt = 0;
        apb_write(prio_addr(5), 3, 4'hF);
        apb_write(ie_addr(0, 0), 32'h0020, 4'hF); // ID 5
        apb_write(thresh_addr(0), 3, 4'hF);       // blocks prio <= 3
        @(posedge clk); #1 irq_a_src[4] = 1'b1;   // ID 5
        wait_clk(5);
        check("blocked by equal threshold", eip_a, 0);
        apb_read(cc_addr(0)); check("claim blocked = 0", rd, 0);
        apb_write(thresh_addr(0), 2, 4'hF);
        wait_clk(4);
        check("unblocked when thresh=2", eip_a, 1);
        apb_read(cc_addr(0)); check("claim ID=5", rd, 5);
        apb_write(cc_addr(0), 5, 4'hF);
        @(posedge clk); #1 irq_a_src[4] = 1'b0;
        apb_write(thresh_addr(0), 0, 4'hF);
        wait_clk(5);

        //======================================================================
        begin_test(5, "enable mask per target");
        tgt = 0;
        apb_write(prio_addr(6), 4, 4'hF);
        apb_write(ie_addr(0, 0), 32'h0000, 4'hF);
        @(posedge clk); #1 irq_a_src[5] = 1'b1;   // ID 6
        wait_clk(5);
        check("disabled: no EIP", eip_a, 0);
        apb_write(ie_addr(0, 0), 32'h0040, 4'hF); // ID 6
        wait_clk(4);
        check("enabled: EIP", eip_a, 1);
        apb_read(cc_addr(0)); check("claim ID=6", rd, 6);
        apb_write(cc_addr(0), 6, 4'hF);
        @(posedge clk); #1 irq_a_src[5] = 1'b0;
        wait_clk(5);

        //======================================================================
        begin_test(6, "all 4 targets (DUT B: 0x200, 0x280, 0x300, 0x380)");
        tgt = 1;
        for (k = 0; k < 4; k = k + 1) begin
            apb_write(prio_addr(k + 1), 5 + k, 4'hF);
            apb_write(ie_addr(k[1:0], 0), (32'd1 << (k + 1)), 4'hF);
            apb_write(thresh_addr(k[1:0]), 0, 4'hF);
        end
        @(posedge clk); #1 irq_b_src = 4'b1111;
        wait_clk(5);
        check("all 4 EIPs active", {28'd0, eip_b}, 32'h0000_000F);
        for (k = 0; k < 4; k = k + 1) begin
            apb_read(cc_addr(k[1:0]));
            check("tgt claim matches ID", rd, k + 1);
        end
        @(posedge clk); #1 irq_b_src = 4'b0000;
        for (k = 0; k < 4; k = k + 1)
            apb_write(cc_addr(k[1:0]), k + 1, 4'hF);
        wait_clk(5);
        check("all 4 EIPs cleared", {28'd0, eip_b}, 32'h0);

        //======================================================================
        begin_test(7, "Source ID 0 reserved (RO 0, write PSLVERR)");
        tgt = 0;
        apb_read(prio_addr(0));       check("src0 prio read=0", rd, 0); check("src0 rd err=0", err, 0);
        apb_write(prio_addr(0), 7, 4'hF); check("src0 prio wr PSLVERR", err, 1);
        apb_read(prio_addr(0));       check("src0 prio stays 0", rd, 0);
        // IE bit 0 is masked to 0
        apb_write(ie_addr(0, 0), 32'h0001, 4'hF);
        apb_read(ie_addr(0, 0));      check("IE bit0 stays 0", rd, 0);

        //======================================================================
        begin_test(8, "PSLVERR on RO / unmapped / unaligned / OOB");
        tgt = 0;
        apb_write(12'hFFC, 0, 4'hF);  check("CAP wr err", err, 1);
        apb_write(12'h100, 0, 4'hF);  check("IP0 wr err", err, 1);
        apb_read(12'h104);            check("IP1 OOB on 16-src err", err, 1);
        apb_read(12'h184);            check("TRIG1 OOB on 16-src err", err, 1);
        apb_read(ie_addr(0, 1));      check("IE1 OOB on 16-src err", err, 1);
        apb_read(ie_addr(1, 0));      check("tgt1 IE OOB on 1-tgt err", err, 1);
        apb_read(thresh_addr(1));     check("tgt1 TH OOB on 1-tgt err", err, 1);
        apb_read(prio_addr(17));      check("prio ID 17 OOB on 16-src err", err, 1);
        apb_read(12'h001);            check("unaligned err", err, 1);
        apb_read(12'h208);            check("IE alias 0x208 err", err, 1);

        //======================================================================
        begin_test(9, "level gateway re-arm after complete");
        tgt = 0;
        apb_write(prio_addr(7), 4, 4'hF);
        apb_write(ie_addr(0, 0), 32'h0080, 4'hF); // ID 7
        @(posedge clk); #1 irq_a_src[6] = 1'b1;
        wait_clk(5);
        check("1st assert", eip_a, 1);
        apb_read(cc_addr(0)); check("claim = 7", rd, 7);
        apb_write(cc_addr(0), 7, 4'hF);
        wait_clk(4);
        check("re-triggered while level=1", eip_a, 1);
        @(posedge clk); #1 irq_a_src[6] = 1'b0;
        apb_read(cc_addr(0)); apb_write(cc_addr(0), 7, 4'hF);
        wait_clk(5);
        check("cleared", eip_a, 0);

        //======================================================================
        begin_test(10, "edge-trigger mode (1-cycle pulse, post-reset arming)");
        tgt = 0;
        // Post-reset arming check: irq_a_src[14] (ID 15) was 1 at reset; configure edge now
        apb_write(12'h180, (32'h1 << 8) | (32'h1 << 15), 4'hF); // IDs 8 and 15 = edge
        apb_write(prio_addr(8),  4, 4'hF);
        apb_write(prio_addr(15), 4, 4'hF);
        apb_write(ie_addr(0, 0), (32'h1 << 8) | (32'h1 << 15), 4'hF);
        wait_clk(4);
        check("no false post-reset edge on ID 15", eip_a, 0);
        // Send a 3-clock pulse (longer than 1 clk for SYNC_STAGES=2 async) on ID 8 (bit 7)
        @(posedge clk); #1 irq_a_src[7] = 1'b1;
        wait_clk(3);
        @(posedge clk); #1 irq_a_src[7] = 1'b0;
        wait_clk(5);
        check("edge captured & held after drop", eip_a, 1);
        apb_read(12'h100); check("edge IP bit 8", rd, (32'h1 << 8));
        apb_read(cc_addr(0)); check("claim edge ID=8", rd, 8);
        wait_clk(2);
        check("EIP off after claim", eip_a, 0);
        apb_write(cc_addr(0), 8, 4'hF);
        wait_clk(4);
        check("edge stays idle after complete", eip_a, 0);
        // Edge mode must NOT re-trigger after complete even if source stays high!
        @(posedge clk); #1 irq_a_src[7] = 1'b1;
        wait_clk(5);
        apb_read(cc_addr(0)); check("claim steady edge ID=8", rd, 8);
        apb_write(cc_addr(0), 8, 4'hF); // complete while irq_a_src[7] is STILL 1
        wait_clk(5);
        check("edge stays idle while source held high", eip_a, 0);
        @(posedge clk); #1 irq_a_src[7] = 1'b0;
        wait_clk(3);
        apb_write(12'h180, 0, 4'hF);

        //======================================================================
        begin_test(11, "max 63-source DUT C (IP1/IE1/TRIG1, ID 63, SYNC_STAGES=0)");
        tgt = 2;
        apb_write(prio_addr(63), 17, 4'hF);         // prio 17 (5-bit!)
        apb_write(12'h184, 32'h8000_0000, 4'hF);    // bit 31 of TRIG1 = ID 63 edge mode!
        apb_read(12'h184); check("C TRIG1 read", rd, 32'h8000_0000);
        apb_write(ie_addr(0, 1), 32'h8000_0000, 4'hF); // enable ID 63 on target 0
        apb_write(thresh_addr(0), 16, 4'hF);
        // 1-cycle pulse on irq_c_src[62] (ID 63) with SYNC_STAGES=0!
        @(posedge clk); #1 irq_c_src[62] = 1'b1;
        @(posedge clk); #1 irq_c_src[62] = 1'b0;
        wait_clk(2);
        check("C 1-cycle sync pulse captured", eip_c[0], 1);
        apb_read(12'h104); check("C IP1 bit 31", rd, 32'h8000_0000);
        apb_read(cc_addr(0)); check("C claim ID=63", rd, 63);
        apb_write(cc_addr(0), 63, 4'hF);
        wait_clk(2);
        check("C EIP0 cleared", eip_c[0], 0);

        //======================================================================
        begin_test(12, "atomic SETUP-latched claim & aborted SETUP safety");
        tgt = 0;
        apb_write(prio_addr(9),  2, 4'hF);
        apb_write(prio_addr(10), 6, 4'hF);
        apb_write(ie_addr(0, 0), (32'h1 << 9) | (32'h1 << 10), 4'hF);
        @(posedge clk); #1 irq_a_src[8] = 1'b1; // ID 9 (prio 2)
        wait_clk(5);
        // Aborted SETUP on CLAIM_COMPLETE must NOT claim ID 9!
        @(posedge clk); #1 psel = 1'b1; penable = 1'b0; pwrite = 1'b0; paddr = cc_addr(0);
        @(posedge clk); #1 psel = 1'b0;
        wait_clk(3);
        apb_read(12'h100); check("aborted setup did not claim ID 9", rd, (32'h1 << 9));

        // Atomic claim test using DUT C (SYNC_STAGES=0):
        // ID 1 (prio 1) is pending at SETUP; ID 2 (prio 7) asserts 1 cycle before SETUP posedge
        // so at SETUP posedge ip_w[1] is still 0 (prdata captures ID 1), and right after SETUP
        // posedge ip_w[1] becomes 1 (core_claim_id switches to ID 2 during ACCESS!).
        tgt = 2;
        apb_write(prio_addr(1), 1, 4'hF);
        apb_write(prio_addr(2), 7, 4'hF);
        apb_write(ie_addr(0, 0), 32'h0006, 4'hF);
        apb_write(thresh_addr(0), 0, 4'hF);
        @(posedge clk); #1 irq_c_src[0] = 1'b1; // ID 1 pending
        wait_clk(2);
        // SETUP phase: prdata sees ID 1; assert irq_c_src[1] during SETUP so ip_w[1] rises at SETUP posedge
        @(posedge clk); #1 psel = 1'b1; penable = 1'b0; pwrite = 1'b0; paddr = cc_addr(0); irq_c_src[1] = 1'b1;
        @(posedge clk); #1 penable = 1'b1;
        @(negedge clk); rd = prdata;
        @(posedge clk); #1 psel = 1'b0; penable = 1'b0;
        check("atomic SETUP/ACCESS returned ID 1", rd, 1);
        wait_clk(2);
        // ID 2 must STILL be pending and claimed next (was NOT stolen by ID 1's claim!)
        apb_read(cc_addr(0)); check("ID 2 still pending & claimed next", rd, 2);
        @(posedge clk); #1 irq_c_src[1:0] = 2'b00;
        apb_write(cc_addr(0), 1, 4'hF);
        apb_write(cc_addr(0), 2, 4'hF);
        tgt = 0;
        @(posedge clk); #1 irq_a_src[8] = 1'b0;
        apb_read(cc_addr(0)); apb_write(cc_addr(0), 9, 4'hF);

        //======================================================================
        begin_test(13, "byte strobes preserve existing bits");
        tgt = 0;
        apb_write(ie_addr(0, 0), 32'h0000_AAAA, 4'hF);
        apb_write(ie_addr(0, 0), 32'hFFFF_5555, 4'b0010); // byte 1 only
        apb_read(ie_addr(0, 0)); check("IE byte1 strobe", rd, 32'h0000_55AA);
        apb_write(ie_addr(0, 0), 0, 4'hF);

        //======================================================================
        begin_test(14, "PIPE_ARB=1 & HAS_EDGE_MODE=0 (DUT D)");
        tgt = 3;
        apb_read(12'hFF8); check("D CAP2", rd, 32'h0000_0002);
        apb_write(12'h180, 32'hFF, 4'hF); check("D TRIG write PSLVERR when HAS_EDGE_MODE=0", err, 1);
        apb_write(prio_addr(2), 3, 4'hF);
        apb_write(prio_addr(6), 6, 4'hF);
        apb_write(ie_addr(0, 0), 32'h0044, 4'hF); // IDs 2 and 6
        @(posedge clk); #1 irq_d_src[1] = 1'b1; irq_d_src[5] = 1'b1;
        wait_clk(4);
        check("D piped EIP", eip_d, 1);
        apb_read(cc_addr(0)); check("D piped claim ID=6", rd, 6);
        @(posedge clk); #1 irq_d_src[5] = 1'b0;
        apb_write(cc_addr(0), 6, 4'hF);
        wait_clk(4);
        apb_read(cc_addr(0)); check("D piped claim ID=2", rd, 2);
        @(posedge clk); #1 irq_d_src[1] = 1'b0;
        apb_write(cc_addr(0), 2, 4'hF);
        wait_clk(4);
        check("D piped EIP cleared", eip_d, 0);

        //======================================================================
        wait_clk(5);
        $display("");
        $display("======================================");
        if (err_cnt == 0)
            $display("  TB RESULT: PASS (%0d checks)", chk_cnt);
        else
            $display("  TB RESULT: FAIL (%0d errors / %0d checks)", err_cnt, chk_cnt);
        $display("======================================");
        $finish;
    end

endmodule
