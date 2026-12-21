//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_timer.v
//  Module      : tb_nexa_timer
//  Description : Self-checking testbench for nexa_apb_timer & nexa_timer_ch.
//                Prints "TB RESULT: PASS" or "TB RESULT: FAIL".
//  DUTs        : A   4 channels, WIDTH=32, PSC_W=32 (default)
//                B   2 channels, WIDTH=16, PSC_W=8
//                C  16 channels, WIDTH=8,  PSC_W=8 (max NUM_CH=16)
//  Tests       : 1   reset state, CAP / CAP2 registers
//                2   one-shot mode with prescaler=0 and prescaler>0 (fires once)
//                3   one-shot re-arm via COUNTER load and via higher COMPARE
//                4   continuous auto-reload mode, tc_o pulse counting
//                5   prescaler divide-by-(N+1) timing
//                6   counter load while running (PSLVERR=0, preserves strobes)
//                7   IRQ enable/disable, ch_irq_o, IRQ_AGG register
//                8   byte strobes preserving non-zero upper/lower bytes
//                9   W1C on STATUS & coincident TC + W1C (event never lost)
//                10  PSLVERR on RO, unmapped, unaligned, and OOB channels
//                11  APB protocol: ghost accesses & back-to-back wr/rd
//                12  16-bit & 16-channel 8-bit DUTs (all 16 channels!)
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_timer;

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

    wire [31:0] prdata_a, prdata_b, prdata_c;
    wire        pready_a, pready_b, pready_c;
    wire        pslverr_a, pslverr_b, pslverr_c;

    wire [31:0] prdata  = (tgt == 2'd0) ? prdata_a  : (tgt == 2'd1) ? prdata_b  : prdata_c;
    wire        pready  = (tgt == 2'd0) ? pready_a  : (tgt == 2'd1) ? pready_b  : pready_c;
    wire        pslverr = (tgt == 2'd0) ? pslverr_a : (tgt == 2'd1) ? pslverr_b : pslverr_c;

    wire        irq_a, irq_b, irq_c;
    wire [3:0]  ch_irq_a, tc_a;
    wire [1:0]  ch_irq_b, tc_b;
    wire [15:0] ch_irq_c, tc_c;

    //--------------------------------------------------------------------------
    // DUT A: 4 channels, 32-bit
    //--------------------------------------------------------------------------
    nexa_apb_timer #(.NUM_CH(4), .WIDTH(32), .PSC_W(32)) dut_a (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_a), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_a), .pready(pready_a), .pslverr(pslverr_a),
        .irq_o(irq_a), .ch_irq_o(ch_irq_a), .tc_o(tc_a)
    );

    //--------------------------------------------------------------------------
    // DUT B: 2 channels, 16-bit counter, 8-bit prescaler
    //--------------------------------------------------------------------------
    nexa_apb_timer #(.NUM_CH(2), .WIDTH(16), .PSC_W(8)) dut_b (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_b), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_b), .pready(pready_b), .pslverr(pslverr_b),
        .irq_o(irq_b), .ch_irq_o(ch_irq_b), .tc_o(tc_b)
    );

    //--------------------------------------------------------------------------
    // DUT C: 16 channels, 8-bit counter, 8-bit prescaler
    //--------------------------------------------------------------------------
    nexa_apb_timer #(.NUM_CH(16), .WIDTH(8), .PSC_W(8)) dut_c (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_c), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_c), .pready(pready_c), .pslverr(pslverr_c),
        .irq_o(irq_c), .ch_irq_o(ch_irq_c), .tc_o(tc_c)
    );

    //--------------------------------------------------------------------------
    // Bookkeeping & monitors
    //--------------------------------------------------------------------------
    integer    err_cnt = 0;
    integer    chk_cnt = 0;
    integer    test_id = 0;
    integer    tc0_cnt = 0;
    integer    tc1_cnt = 0;
    reg [31:0] rd;
    reg        err;

    always @(posedge clk) if (rst_n) begin
        if (tc_a[0]) tc0_cnt = tc0_cnt + 1;
        if (tc_a[1]) tc1_cnt = tc1_cnt + 1;
        if (pready !== 1'b1) begin
            err_cnt = err_cnt + 1;
            $display("[%0t] FAIL MON pready != 1", $time);
        end
        if ((^{irq_a, irq_b, irq_c, ch_irq_a, ch_irq_b, ch_irq_c, tc_a, tc_b, tc_c,
               pslverr_a, pslverr_b, pslverr_c}) === 1'bx) begin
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
            @(negedge clk);
            err = pslverr;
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
            rd  = prdata;
            err = pslverr;
            @(posedge clk); #1;
            psel = 1'b0; penable = 1'b0;
        end
    endtask

    task b2b_wr_rd(input [11:0] a, input [31:0] d);
        begin
            @(posedge clk); #1;
            psel = 1'b1; penable = 1'b0; pwrite = 1'b1;
            paddr = a; pwdata = d; pstrb = 4'hF;
            @(posedge clk); #1;
            penable = 1'b1;
            @(posedge clk); #1;
            penable = 1'b0; pwrite = 1'b0;
            @(posedge clk); #1;
            penable = 1'b1;
            @(negedge clk);
            rd = prdata; err = pslverr;
            @(posedge clk); #1;
            psel = 1'b0; penable = 1'b0;
        end
    endtask

    task wait_clk(input integer n);
        begin repeat (n) @(posedge clk); end
    endtask

    function [11:0] ch_addr;
        input [3:0] c;
        input [2:0] r;
        begin
            ch_addr = {3'd0, c, r, 2'b00};
        end
    endfunction

    localparam [2:0] R_CTRL = 3'd0, R_STATUS = 3'd1, R_PSC = 3'd2,
                     R_CMP  = 3'd3, R_RLD    = 3'd4, R_CNT = 3'd5;

    //--------------------------------------------------------------------------
    // Test sequence
    //--------------------------------------------------------------------------
    integer i, k, coinc_seen;

    initial begin
        wait_clk(5);
        #1 rst_n = 1'b1;
        wait_clk(3);

        //======================================================================
        begin_test(1, "reset state, CAP / CAP2 registers");
        tgt = 0;
        apb_read(12'hF04); check("A CAP",  rd, 32'h544D_2004); check("A CAP no err", err, 0);
        apb_read(12'hF08); check("A CAP2", rd, 32'h0000_0120);
        for (i = 0; i < 4; i = i + 1) begin
            apb_read(ch_addr(i, R_CTRL));   check("CTRL reset",   rd, 0);
            apb_read(ch_addr(i, R_STATUS)); check("STATUS reset", rd, 0);
            apb_read(ch_addr(i, R_PSC));    check("PSC reset",    rd, 0);
            apb_read(ch_addr(i, R_CMP));    check("CMP reset",    rd, 32'hFFFF_FFFF);
            apb_read(ch_addr(i, R_RLD));    check("RLD reset",    rd, 0);
            apb_read(ch_addr(i, R_CNT));    check("CNT reset",    rd, 0);
        end
        check("IRQ off", irq_a, 0);
        tgt = 1;
        apb_read(12'hF04); check("B CAP",  rd, 32'h544D_1002);
        apb_read(12'hF08); check("B CAP2", rd, 32'h0000_0108);
        tgt = 2;
        apb_read(12'hF04); check("C CAP",  rd, 32'h544D_0810);
        apb_read(12'hF08); check("C CAP2", rd, 32'h0000_0108);

        //======================================================================
        begin_test(2, "one-shot with prescaler=0 and prescaler>0 (fires once!)");
        tgt = 0;
        tc0_cnt = 0;
        apb_write(ch_addr(0, R_PSC),  0, 4'hF);
        apb_write(ch_addr(0, R_CMP),  5, 4'hF);
        apb_write(ch_addr(0, R_CNT),  0, 4'hF); check("CNT wr err=0", err, 0);
        apb_write(ch_addr(0, R_CTRL), 32'h05, 4'hF); // EN + IRQ_EN
        wait_clk(15);
        check("one-shot psc=0 tc_o count == 1", tc0_cnt, 1);
        apb_read(ch_addr(0, R_STATUS)); check("TC set", rd, 1);
        apb_read(ch_addr(0, R_CNT));    check("CNT held at 5", rd, 5);
        check("ch_irq_o[0]", ch_irq_a, 4'b0001);
        check("irq_o", irq_a, 1);
        apb_write(ch_addr(0, R_CTRL), 0, 4'hF);
        apb_write(ch_addr(0, R_STATUS), 1, 4'hF);
        wait_clk(2);
        check("irq cleared", irq_a, 0);

        // Critical regression: one-shot with prescaler > 0 must ALSO fire ONLY ONCE!
        tc0_cnt = 0;
        apb_write(ch_addr(0, R_PSC),  3, 4'hF); // divide by 4
        apb_write(ch_addr(0, R_CMP),  2, 4'hF);
        apb_write(ch_addr(0, R_CNT),  0, 4'hF);
        apb_write(ch_addr(0, R_CTRL), 32'h05, 4'hF);
        wait_clk(30);
        check("one-shot psc=3 tc_o count == 1", tc0_cnt, 1);
        apb_read(ch_addr(0, R_STATUS)); check("psc=3 TC set", rd, 1);
        apb_write(ch_addr(0, R_STATUS), 1, 4'hF);
        wait_clk(20);
        apb_read(ch_addr(0, R_STATUS)); check("psc=3 no spurious re-fire", rd, 0);
        apb_write(ch_addr(0, R_CTRL), 0, 4'hF);
        apb_write(ch_addr(0, R_PSC),  0, 4'hF);

        //======================================================================
        begin_test(3, "one-shot re-arm via COUNTER load and via higher COMPARE");
        tgt = 0;
        tc0_cnt = 0;
        apb_write(ch_addr(0, R_CMP), 3, 4'hF);
        apb_write(ch_addr(0, R_CNT), 0, 4'hF);
        apb_write(ch_addr(0, R_CTRL), 32'h05, 4'hF);
        wait_clk(8);
        check("first shot", tc0_cnt, 1);
        apb_write(ch_addr(0, R_STATUS), 1, 4'hF);
        // raise compare to 6 while still enabled
        apb_write(ch_addr(0, R_CMP), 6, 4'hF);
        wait_clk(8);
        check("second shot after raising CMP", tc0_cnt, 2);
        apb_read(ch_addr(0, R_CNT)); check("CNT at 6", rd, 6);
        // reload COUNTER to 4 -> fires a 3rd time
        apb_write(ch_addr(0, R_CNT), 4, 4'hF);
        wait_clk(6);
        check("third shot after load", tc0_cnt, 3);
        // reload COUNTER to same value as COMPARE (6) -> fires a 4th time!
        apb_write(ch_addr(0, R_CNT), 6, 4'hF);
        wait_clk(4);
        check("fourth shot after load==compare", tc0_cnt, 4);
        apb_write(ch_addr(0, R_CTRL), 0, 4'hF);
        apb_write(ch_addr(0, R_STATUS), 1, 4'hF);

        //======================================================================
        begin_test(4, "continuous auto-reload mode");
        tgt = 0;
        tc1_cnt = 0;
        apb_write(ch_addr(1, R_PSC),  0, 4'hF);
        apb_write(ch_addr(1, R_CMP),  3, 4'hF);
        apb_write(ch_addr(1, R_RLD),  1, 4'hF); // period = 1,2,3 (3 ticks)
        apb_write(ch_addr(1, R_CNT),  0, 4'hF); // 0,1,2,3 (4 ticks first)
        apb_write(ch_addr(1, R_CTRL), 32'h07, 4'hF);
        wait_clk(15);
        apb_write(ch_addr(1, R_CTRL), 0, 4'hF);
        check("continuous multiple TCs", (tc1_cnt >= 3), 1);
        apb_read(ch_addr(1, R_STATUS)); check("continuous STATUS=1", rd, 1);
        apb_write(ch_addr(1, R_STATUS), 1, 4'hF);

        //======================================================================
        begin_test(5, "prescaler divide-by-(N+1)");
        tgt = 0;
        apb_write(ch_addr(2, R_PSC), 4, 4'hF); // tick every 5 clocks
        apb_write(ch_addr(2, R_CMP), 2, 4'hF);
        apb_write(ch_addr(2, R_CNT), 0, 4'hF);
        apb_write(ch_addr(2, R_CTRL), 32'h05, 4'hF);
        wait_clk(5);
        apb_read(ch_addr(2, R_CNT)); check("PSC cnt=1", rd, 1);
        wait_clk(5);
        apb_read(ch_addr(2, R_CNT)); check("PSC cnt=2", rd, 2);
        wait_clk(5);
        apb_read(ch_addr(2, R_STATUS)); check("PSC TC", rd, 1);
        apb_write(ch_addr(2, R_CTRL), 0, 4'hF);
        apb_write(ch_addr(2, R_STATUS), 1, 4'hF);
        apb_write(ch_addr(2, R_PSC), 0, 4'hF);

        //======================================================================
        begin_test(6, "counter load while running (no PSLVERR)");
        tgt = 0;
        apb_write(ch_addr(0, R_CMP), 100, 4'hF);
        apb_write(ch_addr(0, R_CNT), 0, 4'hF); check("CNT load err=0", err, 0);
        apb_write(ch_addr(0, R_CTRL), 32'h01, 4'hF);
        wait_clk(4);
        apb_write(ch_addr(0, R_CNT), 98, 4'hF); check("CNT load running err=0", err, 0);
        wait_clk(5);
        apb_read(ch_addr(0, R_STATUS)); check("TC after load to 98", rd, 1);
        apb_write(ch_addr(0, R_CTRL), 0, 4'hF);
        apb_write(ch_addr(0, R_STATUS), 1, 4'hF);

        //======================================================================
        begin_test(7, "IRQ enable/disable, ch_irq_o, IRQ_AGG");
        tgt = 0;
        apb_write(ch_addr(0, R_CMP), 1, 4'hF);
        apb_write(ch_addr(0, R_CNT), 0, 4'hF);
        apb_write(ch_addr(0, R_CTRL), 32'h01, 4'hF); // EN only, IRQ_EN=0
        wait_clk(5);
        apb_read(ch_addr(0, R_STATUS)); check("TC with IRQ_EN=0", rd, 1);
        check("irq_a off", irq_a, 0);
        check("ch_irq_a off", ch_irq_a, 4'b0000);
        apb_read(12'hF00); check("AGG 0", rd, 0);
        apb_write(ch_addr(0, R_CTRL), 32'h05, 4'hF); // enable IRQ
        wait_clk(2);
        check("irq_a on", irq_a, 1);
        check("ch_irq_a[0] on", ch_irq_a, 4'b0001);
        apb_read(12'hF00); check("AGG bit 0", rd, 1);
        apb_write(ch_addr(0, R_CTRL), 0, 4'hF);
        apb_write(ch_addr(0, R_STATUS), 1, 4'hF);

        //======================================================================
        begin_test(8, "byte strobes preserve existing bytes");
        tgt = 0;
        apb_write(ch_addr(0, R_CMP), 32'h1122_3344, 4'hF);
        apb_write(ch_addr(0, R_CMP), 32'hAABB_CCDD, 4'b0001);
        apb_read(ch_addr(0, R_CMP)); check("CMP b0", rd, 32'h1122_33DD);
        apb_write(ch_addr(0, R_CMP), 32'hAABB_CCDD, 4'b0100);
        apb_read(ch_addr(0, R_CMP)); check("CMP b2", rd, 32'h11BB_33DD);
        apb_write(ch_addr(0, R_CMP), 32'h0000_0000, 4'b0000);
        apb_read(ch_addr(0, R_CMP)); check("CMP b0000", rd, 32'h11BB_33DD);
        apb_write(ch_addr(0, R_RLD), 32'hDEAD_BEEF, 4'hF);
        apb_write(ch_addr(0, R_RLD), 32'h1234_5678, 4'b1010);
        apb_read(ch_addr(0, R_RLD)); check("RLD b1010", rd, 32'h12AD_56EF);
        apb_write(ch_addr(0, R_CNT), 32'hCAFE_BABE, 4'hF);
        apb_write(ch_addr(0, R_CNT), 32'h0099_0011, 4'b0101);
        apb_read(ch_addr(0, R_CNT)); check("CNT b0101", rd, 32'hCA99_BA11);
        apb_write(ch_addr(0, R_CNT), 0, 4'hF);
        apb_write(ch_addr(0, R_RLD), 0, 4'hF);
        apb_write(ch_addr(0, R_CMP), 32'hFFFF_FFFF, 4'hF);

        //======================================================================
        begin_test(9, "W1C on STATUS & coincident TC + W1C");
        tgt = 0;
        apb_write(ch_addr(3, R_CMP), 1, 4'hF);
        apb_write(ch_addr(3, R_CNT), 0, 4'hF);
        apb_write(ch_addr(3, R_CTRL), 32'h05, 4'hF);
        wait_clk(5);
        apb_write(ch_addr(3, R_STATUS), 0, 4'hF); // write 0: no effect
        apb_read(ch_addr(3, R_STATUS)); check("W1C 0 keeps TC", rd, 1);
        apb_write(ch_addr(3, R_STATUS), 1, 4'b0010); // wrong byte strobe
        apb_read(ch_addr(3, R_STATUS)); check("W1C wrong strobe keeps TC", rd, 1);
        apb_write(ch_addr(3, R_STATUS), 1, 4'b0001); // valid W1C
        wait_clk(2);
        apb_read(ch_addr(3, R_STATUS)); check("W1C clears TC", rd, 0);
        apb_write(ch_addr(3, R_CTRL), 0, 4'hF);

        // Coincident TC + W1C on exact same clock edge (one-shot so TC fires only ONCE!)
        apb_write(ch_addr(3, R_CMP), 4, 4'hF);
        apb_write(ch_addr(3, R_CNT), 0, 4'hF);
        apb_write(ch_addr(3, R_CTRL), 32'h05, 4'hF); // one-shot, EN=1, IRQ_EN=1
        // Wait until tc_a[3] pulses (fires at cnt==4), and issue W1C right when it fires!
        // Wait up to 20 cycles for tc_w[3] so mutants that break tc never hang
        coinc_seen = 0;
        for (k = 0; k < 20 && !coinc_seen; k = k + 1) begin
            @(posedge clk);
            if (dut_a.tc_w[3])
                coinc_seen = 1;
        end
        // Re-arm and align apb_write ACCESS posedge with tc_hit_w[3]==1:
        // R_CNT ACCESS loads 0; wait_clk(2) -> cnt=2; apb_write SETUP=cnt3, ACCESS=cnt4 -> tc_hit_w[3]==1 & st_clr==1
        apb_write(ch_addr(3, R_STATUS), 1, 4'hF);
        apb_write(ch_addr(3, R_CNT), 0, 4'hF);
        wait_clk(2);
        apb_write(ch_addr(3, R_STATUS), 1, 4'hF);
        apb_read(ch_addr(3, R_STATUS));
        check("coincident TC not lost by W1C", rd, 1);
        apb_write(ch_addr(3, R_CTRL), 0, 4'hF);
        apb_write(ch_addr(3, R_STATUS), 1, 4'hF);

        //======================================================================
        begin_test(10, "PSLVERR on RO, unmapped, unaligned, OOB channels");
        tgt = 0;
        apb_write(12'hF00, 0, 4'hF); check("AGG wr err",  err, 1);
        apb_write(12'hF04, 0, 4'hF); check("CAP wr err",  err, 1);
        apb_write(12'hF08, 0, 4'hF); check("CAP2 wr err", err, 1);
        apb_read(12'hF0C);           check("unmapped 0xF0C err", err, 1);
        apb_read(12'hF10);           check("no alias 0xF10 err", err, 1);
        apb_read(12'h001);           check("unaligned 0x001 err", err, 1);
        apb_read(ch_addr(0, 3'd6));  check("reserved offset 0x18 err", err, 1);
        apb_read(ch_addr(4, R_CTRL));check("ch4 OOB on 4ch DUT err", err, 1);
        apb_read(ch_addr(15,R_CTRL));check("ch15 OOB on 4ch DUT err", err, 1);

        //======================================================================
        begin_test(11, "APB protocol: ghost accesses & back-to-back");
        tgt = 0;
        apb_write(ch_addr(0, R_RLD), 32'h0, 4'hF);
        // orphan ACCESS without SETUP
        @(posedge clk); #1 psel = 1'b0; penable = 1'b1; pwrite = 1'b1;
        paddr = ch_addr(0, R_RLD); pwdata = 32'hDEAD_C0DE; pstrb = 4'hF;
        wait_clk(2); #1 penable = 1'b0; pwrite = 1'b0;
        apb_read(ch_addr(0, R_RLD)); check("no write without psel", rd, 0);
        // aborted SETUP without ACCESS
        @(posedge clk); #1 psel = 1'b1; penable = 1'b0; pwrite = 1'b1;
        paddr = ch_addr(0, R_RLD); pwdata = 32'hDEAD_C0DE; pstrb = 4'hF;
        @(posedge clk); #1 psel = 1'b0; pwrite = 1'b0;
        wait_clk(2);
        apb_read(ch_addr(0, R_RLD)); check("no write on aborted setup", rd, 0);
        // back-to-back write -> read
        b2b_wr_rd(ch_addr(0, R_RLD), 32'h1234_5678); check("b2b RLD", rd, 32'h1234_5678);
        apb_write(ch_addr(0, R_RLD), 0, 4'hF);

        //======================================================================
        begin_test(12, "16-bit DUT B & 16-channel 8-bit DUT C");
        tgt = 1;
        apb_write(ch_addr(1, R_CMP), 32'hFFFF_0004, 4'hF); // upper 16b ignored
        apb_read(ch_addr(1, R_CMP)); check("B 16-bit mask", rd, 32'h0000_0004);
        apb_write(ch_addr(1, R_CNT), 0, 4'hF);
        apb_write(ch_addr(1, R_CTRL), 32'h05, 4'hF);
        wait_clk(10);
        check("B irq", irq_b, 1);
        check("B ch_irq_o", ch_irq_b, 2'b10);
        apb_write(ch_addr(1, R_CTRL), 0, 4'hF);
        apb_write(ch_addr(1, R_STATUS), 1, 4'hF);

        // DUT C: test all 16 channels including channel 15!
        tgt = 2;
        for (i = 0; i < 16; i = i + 1) begin
            apb_write(ch_addr(i, R_CMP), 8'h02 + i[7:0], 4'hF);
            apb_write(ch_addr(i, R_CNT), 0, 4'hF);
            apb_write(ch_addr(i, R_CTRL), 32'h05, 4'hF);
        end
        wait_clk(25);
        apb_read(12'hF00); check("C all 16 channels AGG", rd, 32'h0000_FFFF);
        check("C ch_irq_o all 16", ch_irq_c, 16'hFFFF);
        check("C irq_o", irq_c, 1);
        apb_read(ch_addr(15, R_STATUS)); check("C ch15 TC", rd, 1);
        for (i = 0; i < 16; i = i + 1) begin
            apb_write(ch_addr(i, R_CTRL), 0, 4'hF);
            apb_write(ch_addr(i, R_STATUS), 1, 4'hF);
        end
        wait_clk(2);
        check("C irq_o cleared", irq_c, 0);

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
