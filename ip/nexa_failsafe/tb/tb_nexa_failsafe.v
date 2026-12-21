//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_failsafe.v
//  Module      : tb_nexa_failsafe
//  Description : Self-checking testbench for nexa_apb_failsafe (+ wdt/mon/arm).
//                Prints "TB RESULT: PASS" or "TB RESULT: FAIL".
//  DUTs        : A  small config (2 HB, 2 FLT, 2 pre-arm, CNT_W=8, tick = 4 clk)
//                B  maximum config (16 HB, 14 FLT, IN_SYNC=2, CNT_W=16)
//                D  leanest config (HAS_DIAG=0, FIXED_LATCH=1, HAS_T2=0, TICK_FIXED=1)
//                C  stripped config (no window, no auto-disarm, external tick,
//                   APB_LIGHT = 1: combinational PRDATA, no regif, HB_SHARED = 1)
//  Tests       : 1   reset state, CAP / CAP2 / VERSION, reset values
//                2   watchdog: stage 1, stage 2, reset request, cause, kick keys
//                3   windowed watchdog (early kick rejected, valid kick)
//                4   WDT lock (PSLVERR) and release by reset
//                5   heartbeat source: HOLD, latched / non-latched
//                6   fault input: debounce, KILL, IRQ, clear command
//                7   arm FSM: reject reasons, keys, HOLD while armed, kill
//                    lock-out, SW kill, throttle rule, RC switch, auto-disarm
//                8   RC switch already ON at power-up must not arm
//                9   PSLVERR cases, byte strobes
//                10  reset cause survives a WDT reset, POR sets it again
//                11  DUT B: 31 sources (ACT1 word), HB[15], strobes
//                12  DUT C: removed features are RAZ/WI, external tick works
//                13  action priority KILL > LAND > HOLD, arm state follows, fall-back
//                14  DUT B: sources >= 16 (SRC_ACT1) driven by asynchronous inputs
//                    through the IN_SYNC=2 synchroniser, latch, W1C clear
//                15  watchdog halt (HALT_EN on / off)
//                16  DUT C: WDT_EXP_KILL = 0, stage 2 follows the source action
//                17  IRQ_STAT bits ARM_CHG / ARM_REJ, IRQ_EN masking
//                18  DUT D: leanest config (no diagnostics/IRQ, fixed latch, no T2,
//                    fixed tick divider): removed registers read 0, behaviour holds
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_failsafe;

    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    reg por_n = 1'b0;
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

    wire [31:0] prdata  = (tgt == 2'd1) ? prdata_b  : (tgt == 2'd2) ? prdata_c  :
                          (tgt == 2'd3) ? prdata_d  : prdata_a;
    wire        pready  = (tgt == 2'd1) ? pready_b  : (tgt == 2'd2) ? pready_c  :
                          (tgt == 2'd3) ? pready_d  : pready_a;
    wire        pslverr = (tgt == 2'd1) ? pslverr_b : (tgt == 2'd2) ? pslverr_c :
                          (tgt == 2'd3) ? pslverr_d : pslverr_a;

    //--------------------------------------------------------------------------
    // DUT A
    //--------------------------------------------------------------------------
    reg  [1:0] alive_a  = 2'b00;
    reg  [1:0] flt_a    = 2'b00;
    reg  [1:0] prearm_a = 2'b00;
    reg        rc_a = 1'b0, thr_a = 1'b0, halt_a = 1'b0, kick_a = 1'b0;

    wire       armed_a, motor_a, fs_active_a, fs_kill_a, wdt_rst_a, irq_a, tick_o_a;
    wire [1:0] arm_state_a, fs_action_a;

    nexa_apb_failsafe #(
        .NUM_HB(2), .NUM_FLT(2), .NUM_PREARM(2),
        .CNT_W(8), .HB_W(8), .DEB_W(4), .TICK_W(8),
        .RST_HOLD(4), .TICK_DIV_RST(3),
        .HB_TMO_RST(50), .WDT_T1_RST(20), .WDT_T2_RST(10)
    ) dut_a (
        .clk(clk), .rst_n(rst_n), .por_n(por_n),
        .psel(psel_a), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_a), .pready(pready_a), .pslverr(pslverr_a),
        .tick_i(1'b0), .tick_o(tick_o_a),
        .alive_i(alive_a), .flt_i(flt_a), .prearm_i(prearm_a),
        .rc_arm_i(rc_a), .thr_low_i(thr_a),
        .wdt_halt_i(halt_a), .wdt_kick_i(kick_a),
        .armed_o(armed_a), .motor_en_o(motor_a), .arm_state_o(arm_state_a),
        .fs_action_o(fs_action_a), .fs_active_o(fs_active_a), .fs_kill_o(fs_kill_a),
        .wdt_rst_req_o(wdt_rst_a), .irq_o(irq_a)
    );

    //--------------------------------------------------------------------------
    // DUT B (maximum configuration, synchronisers on)
    //--------------------------------------------------------------------------
    reg  [15:0] alive_b = 16'd0;
    reg  [13:0] flt_b   = 14'd0;
    reg  [3:0]  prearm_b = 4'd0;
    reg         rc_b = 1'b0, thr_b = 1'b0, halt_b = 1'b0, kick_b = 1'b0;
    wire       armed_b, motor_b, fs_active_b, fs_kill_b, wdt_rst_b, irq_b;
    wire [1:0] arm_state_b, fs_action_b;

    nexa_apb_failsafe #(
        .NUM_HB(16), .NUM_FLT(14), .NUM_PREARM(4),
        .CNT_W(16), .HB_W(16), .DEB_W(8), .TICK_W(24), .IN_SYNC(2)
    ) dut_b (
        .clk(clk), .rst_n(rst_n), .por_n(por_n),
        .psel(psel_b), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_b), .pready(pready_b), .pslverr(pslverr_b),
        .tick_i(1'b0), .tick_o(),
        .alive_i(alive_b), .flt_i(flt_b), .prearm_i(prearm_b),
        .rc_arm_i(rc_b), .thr_low_i(thr_b),
        .wdt_halt_i(halt_b), .wdt_kick_i(kick_b),
        .armed_o(armed_b), .motor_en_o(motor_b), .arm_state_o(arm_state_b),
        .fs_action_o(fs_action_b), .fs_active_o(fs_active_b), .fs_kill_o(fs_kill_b),
        .wdt_rst_req_o(wdt_rst_b), .irq_o(irq_b)
    );

    //--------------------------------------------------------------------------
    // DUT C (stripped: no window, no auto-disarm, external tick)
    //--------------------------------------------------------------------------
    reg  [1:0] alive_c = 2'b00;
    reg        flt_c = 1'b0, prearm_c = 1'b0, tick_c = 1'b0;
    integer    tdiv_c = 0;
    wire       armed_c, motor_c, fs_active_c, fs_kill_c, wdt_rst_c, irq_c;
    wire [1:0] arm_state_c, fs_action_c;

    always @(posedge clk) begin                    // 1 tick every 4 clocks
        tdiv_c <= (tdiv_c == 3) ? 0 : tdiv_c + 1;
        tick_c <= (tdiv_c == 3);
    end

    nexa_apb_failsafe #(
        .NUM_HB(2), .NUM_FLT(1), .NUM_PREARM(1),
        .CNT_W(8), .HB_W(8), .DEB_W(4), .TICK_W(8),
        .TICK_EXT(1), .HAS_WIN(0), .HAS_AUTODIS(0), .APB_LIGHT(1), .HB_SHARED(1),
        .RST_HOLD(2), .WDT_EXP_KILL(0), .TICK_DIV_RST(0),
        .HB_TMO_RST(50), .WDT_T1_RST(20), .WDT_T2_RST(10)
    ) dut_c (
        .clk(clk), .rst_n(rst_n), .por_n(por_n),
        .psel(psel_c), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_c), .pready(pready_c), .pslverr(pslverr_c),
        .tick_i(tick_c), .tick_o(),
        .alive_i(alive_c), .flt_i(flt_c), .prearm_i(prearm_c),
        .rc_arm_i(1'b0), .thr_low_i(1'b1),
        .wdt_halt_i(1'b0), .wdt_kick_i(1'b0),
        .armed_o(armed_c), .motor_en_o(motor_c), .arm_state_o(arm_state_c),
        .fs_action_o(fs_action_c), .fs_active_o(fs_active_c), .fs_kill_o(fs_kill_c),
        .wdt_rst_req_o(wdt_rst_c), .irq_o(irq_c)
    );

    //--------------------------------------------------------------------------
    // DUT D (leanest: no diagnostics/IRQ, fixed latch, no T2, fixed tick divider)
    //--------------------------------------------------------------------------
    reg        alive_d = 1'b0, flt_d = 1'b0, prearm_d = 1'b0;
    wire       armed_d, motor_d, fs_active_d, fs_kill_d, wdt_rst_d, irq_d, tick_o_d;
    wire [1:0] arm_state_d, fs_action_d;

    nexa_apb_failsafe #(
        .NUM_HB(1), .NUM_FLT(1), .NUM_PREARM(1),
        .CNT_W(8), .HB_W(8), .DEB_W(4), .TICK_W(8),
        .TICK_FIXED(1), .TICK_DIV_RST(3),
        .HAS_WIN(0), .HAS_AUTODIS(0), .HAS_DIAG(0), .FIXED_LATCH(1), .HAS_T2(0),
        .RST_HOLD(2), .HB_TMO_RST(50), .WDT_T1_RST(10), .WDT_T2_RST(2)
    ) dut_d (
        .clk(clk), .rst_n(rst_n), .por_n(por_n),
        .psel(psel_d), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_d), .pready(pready_d), .pslverr(pslverr_d),
        .tick_i(1'b0), .tick_o(tick_o_d),
        .alive_i(alive_d), .flt_i(flt_d), .prearm_i(prearm_d),
        .rc_arm_i(1'b0), .thr_low_i(1'b1),
        .wdt_halt_i(1'b0), .wdt_kick_i(1'b0),
        .armed_o(armed_d), .motor_en_o(motor_d), .arm_state_o(arm_state_d),
        .fs_action_o(fs_action_d), .fs_active_o(fs_active_d), .fs_kill_o(fs_kill_d),
        .wdt_rst_req_o(wdt_rst_d), .irq_o(irq_d)
    );

    //--------------------------------------------------------------------------
    // Bookkeeping, monitors, heartbeat generator
    //--------------------------------------------------------------------------
    integer    err_cnt = 0;
    integer    chk_cnt = 0;
    integer    test_id = 0;
    reg [31:0] rd;
    reg        err;
    reg        rst_seen = 1'b0;
    reg        rst_seen_c = 1'b0;

    integer tick_cnt = 0;
    always @(posedge clk) if (tick_o_a) tick_cnt = tick_cnt + 1;

    always @(posedge clk) begin
        if (wdt_rst_a) rst_seen <= 1'b1;
        if (wdt_rst_c) rst_seen_c <= 1'b1;
        if (rst_n && pready !== 1'b1) begin
            err_cnt = err_cnt + 1;
            $display("[%0t] FAIL MON pready != 1", $time);
        end
        if (rst_n && ((^{armed_a, motor_a, arm_state_a, fs_action_a, fs_active_a,
                         fs_kill_a, wdt_rst_a, irq_a, pslverr_a,
                         armed_b, motor_b, fs_action_b, irq_b, pslverr_b,
                         armed_c, motor_c, fs_action_c, irq_c, pslverr_c,
                         armed_d, motor_d, fs_action_d, irq_d, pslverr_d}) === 1'bx)) begin
            err_cnt = err_cnt + 1;
            $display("[%0t] FAIL MON X detected on outputs", $time);
        end
        // safety invariant: a killed or disarmed system never drives the motors
        if (rst_n && (motor_a === 1'b1) && (armed_a !== 1'b1)) begin
            err_cnt = err_cnt + 1;
            $display("[%0t] FAIL MON motor_en_o high while not armed", $time);
        end
    end

    // heartbeat source 0: one alive pulse every 10 clocks while hb0_run = 1
    reg     hb0_run = 1'b0;
    integer hb0_div = 0;
    always @(posedge clk) begin
        if (hb0_run) begin
            hb0_div  <= (hb0_div == 9) ? 0 : hb0_div + 1;
            alive_a[0] <= (hb0_div == 0);
        end else begin
            hb0_div  <= 0;
            alive_a[0] <= 1'b0;
        end
    end

    // heartbeat source 1: one alive pulse every 10 clocks while hb1_run = 1
    reg     hb1_run = 1'b0;
    integer hb1_div = 0;
    always @(posedge clk) begin
        if (hb1_run) begin
            hb1_div  <= (hb1_div == 9) ? 0 : hb1_div + 1;
            alive_a[1] <= (hb1_div == 0);
        end else begin
            hb1_div  <= 0;
            alive_a[1] <= 1'b0;
        end
    end

    // heartbeat source of DUT D: one alive pulse every 10 clocks while hbd_run = 1
    reg     hbd_run = 1'b0;
    integer hbd_div = 0;
    integer tick_cnt_d = 0;
    always @(posedge clk) begin
        if (tick_o_d) tick_cnt_d = tick_cnt_d + 1;
        if (hbd_run) begin
            hbd_div  <= (hbd_div == 9) ? 0 : hbd_div + 1;
            alive_d  <= (hbd_div == 0);
        end else begin
            hbd_div  <= 0;
            alive_d  <= 1'b0;
        end
    end

    task check(input [639:0] name, input [31:0] got, input [31:0] exp);
        begin
            chk_cnt = chk_cnt + 1;
            if (got !== exp) begin
                err_cnt = err_cnt + 1;
                $display("[%0t] FAIL (test %0d) %0s : got 0x%08h, expected 0x%08h",
                         $time, test_id, name, got, exp);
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
            psel = 1'b0; penable = 1'b0; pwrite = 1'b0; pstrb = 4'hF;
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

    task wait_clk(input integer n);
        begin repeat (n) @(posedge clk); end
    endtask

    // wait (bounded) for a DUT-A output to reach a value, then check it
    task wait_fs(input [1:0] exp, input integer maxn);
        integer n;
        begin
            n = 0;
            while (fs_action_a !== exp && n < maxn) begin @(posedge clk); n = n + 1; end
            check("fs_action_o", fs_action_a, exp);
        end
    endtask

    task wait_state(input [1:0] exp, input integer maxn);
        integer n;
        begin
            n = 0;
            while (arm_state_a !== exp && n < maxn) begin @(posedge clk); n = n + 1; end
            check("arm_state_o", arm_state_a, exp);
        end
    endtask

    task wait_armed(input exp, input integer maxn);
        integer n;
        begin
            n = 0;
            while (armed_a !== exp && n < maxn) begin @(posedge clk); n = n + 1; end
            check("armed_o", armed_a, exp);
        end
    endtask

    task wait_fs_b(input [1:0] exp, input integer maxn);
        integer k;
        begin
            k = 0;
            while (fs_action_b !== exp && k < maxn) begin @(posedge clk); k = k + 1; end
            check("fs_action_o (DUT B)", fs_action_b, exp);
        end
    endtask

    task wait_fs_c(input [1:0] exp, input integer maxn);
        integer k;
        begin
            k = 0;
            while (fs_action_c !== exp && k < maxn) begin @(posedge clk); k = k + 1; end
            check("fs_action_o (DUT C)", fs_action_c, exp);
        end
    endtask

    task wait_fs_d(input [1:0] exp, input integer maxn);
        integer k;
        begin
            k = 0;
            while (fs_action_d !== exp && k < maxn) begin @(posedge clk); k = k + 1; end
            check("fs_action_o (DUT D)", fs_action_d, exp);
        end
    endtask

    // system reset (por_n stays high): rc_lvl is the RC switch level during reset
    task do_reset(input rc_lvl);
        begin
            hb0_run = 1'b0;
            hb1_run = 1'b0;
            hbd_run = 1'b0;
            rc_a    = rc_lvl;
            rst_n   = 1'b0;
            repeat (3) @(posedge clk);
            #1 rst_n = 1'b1;
            repeat (2) @(posedge clk);
        end
    endtask

    localparam [31:0] KEY_ARM   = 32'hA5A5_0001,
                      KEY_DIS   = 32'hA5A5_0000,
                      KEY_KILL  = 32'hA5A5_0002,
                      KEY_CLEAR = 32'hA5A5_0003,
                      KEY_KICK  = 32'h5AFE_C0DE;

    // register byte offsets
    localparam [11:0] A_CTRL = 12'h000, A_TICK = 12'h004, A_STATUS = 12'h008,
                      A_CMD  = 12'h00C, A_AFAIL = 12'h010, A_PMASK = 12'h014,
                      A_PSTAT = 12'h018, A_AUTO = 12'h01C, A_SEN = 12'h020,
                      A_SLAT = 12'h024, A_SLIVE = 12'h028, A_SSTAT = 12'h02C,
                      A_ACT0 = 12'h030, A_ACT1 = 12'h034, A_DEB = 12'h038,
                      A_IEN = 12'h03C, A_ISTAT = 12'h040,
                      A_WCTRL = 12'h080, A_WT1 = 12'h084, A_WT2 = 12'h088,
                      A_WWIN = 12'h08C, A_WKICK = 12'h090, A_WCNT = 12'h094,
                      A_WSTAT = 12'h098, A_CAUSE = 12'h09C, A_HB0 = 12'h100;

    integer n;

    //--------------------------------------------------------------------------
    // Main sequence
    //--------------------------------------------------------------------------
    initial begin
        #20_000_000;
        $display("TB RESULT: FAIL (global timeout)");
        $finish;
    end

    initial begin
        rst_n = 1'b0; por_n = 1'b0;
        repeat (5) @(posedge clk);
        #1 por_n = 1'b1; rst_n = 1'b1;
        wait_clk(3);

        //======================================================================
        begin_test(1, "reset state, CAP, reset values");
        tgt = 1'b0;
        check("armed_o",    armed_a,      0);
        check("motor_en_o", motor_a,      0);
        check("fs_action",  fs_action_a,  0);
        check("fs_active",  fs_active_a,  0);
        check("irq_o",      irq_a,        0);
        check("wdt_rst",    wdt_rst_a,    0);
        apb_read(12'hF00);  check("CAP",     rd, 32'h4653_0202);
        apb_read(12'hF04);  check("CAP2",    rd, 32'h0802_0408);
        apb_read(12'hF08);  check("VERSION", rd, 32'h0001_0300);
        apb_read(12'hF0C);  check("CAP3",    rd, 32'h0000_A308);
        tick_cnt = 0;  wait_clk(40);
        check("A tick_o ~10 pulses / 40 clk", (tick_cnt >= 9 && tick_cnt <= 11), 1);
        apb_read(A_CTRL);   check("CTRL",    rd, 32'h0000_000C);
        apb_read(A_TICK);   check("TICK",    rd, 32'd3);
        apb_read(A_PMASK);  check("PMASK",   rd, 32'h3);
        apb_read(A_SLAT);   check("SLAT",    rd, 32'h1F);
        apb_read(A_SEN);    check("SEN",     rd, 32'h0);
        apb_read(A_WCTRL);  check("WCTRL",   rd, 32'h2);
        apb_read(A_WT1);    check("WT1",     rd, 32'd20);
        apb_read(A_WT2);    check("WT2",     rd, 32'd10);
        apb_read(A_HB0);    check("HB0",     rd, 32'd50);
        apb_read(A_CAUSE);  check("CAUSE POR", rd, 32'h1);
        apb_write(A_CAUSE, 32'h3, 4'hF);
        apb_read(A_CAUSE);  check("CAUSE cleared", rd, 32'h0);

        //======================================================================
        begin_test(2, "watchdog stages, reset request, keys");
        rst_seen = 1'b0;
        apb_write(A_WCTRL, 32'h3, 4'hF);                  // EN | RST_EN
        rd = 0; n = 0;
        while (rd[1:0] != 2'd1 && n < 60) begin apb_read(A_WSTAT); n = n + 1; end
        check("WDT stage 1", rd[1:0], 1);
        rd = 0; n = 0;
        while (rd[1:0] != 2'd2 && n < 60) begin apb_read(A_WSTAT); n = n + 1; end
        check("WDT stage 2", rd[1:0], 2);
        wait_clk(6);
        check("rst request seen", rst_seen, 1);
        check("rst request released", wdt_rst_a, 0);
        wait_fs(2'd3, 20);                                // stage 2 forces KILL
        check("fs_kill_o", fs_kill_a, 1);
        apb_read(A_ISTAT);  check("IRQ PRE|EXP|FS", rd & 32'h0B, 32'h0B);
        apb_read(A_CAUSE);  check("CAUSE WDT only", rd, 32'h2);
        apb_write(A_CAUSE, 32'h3, 4'hF);
        apb_write(A_WKICK, 32'h1234_5678, 4'hF);          // wrong key
        wait_clk(3);
        apb_read(A_WSTAT);  check("bad kick flag, still expired", rd, 32'h102);
        apb_write(A_WKICK, KEY_KICK, 4'h3);               // right key, partial strobe
        wait_clk(3);
        apb_read(A_WSTAT);  check("partial-strobe kick rejected", rd & 32'h3, 2);
        apb_write(A_WKICK, KEY_KICK, 4'hF);               // good kick
        wait_clk(3);
        apb_read(A_WSTAT);  check("kick -> stage 0", rd & 32'h3, 0);
        wait_fs(2'd0, 20);
        apb_write(A_WSTAT, 32'h100, 4'hF);
        apb_read(A_WSTAT);  check("bad kick W1C", rd, 0);
        apb_write(A_WCTRL, 32'h0, 4'hF);                  // disable
        apb_write(A_ISTAT, 32'h3F, 4'hF);
        // hardware kick: rising edge only, held-high does not keep it alive
        apb_write(A_WCTRL, 32'h0B, 4'hF);                 // EN|RST|HWKICK
        wait_clk(40);
        kick_a = 1'b1;  wait_clk(3);
        apb_read(A_WCNT);  check("HW kick reloaded counter", (rd >= 17 && rd <= 20), 1);
        wait_clk(120);                                    // kick_a still high
        apb_read(A_WSTAT); check("stuck-high kick does not feed WDT", (rd[1:0] != 0), 1);
        kick_a = 1'b0;
        apb_write(A_WCTRL, 32'h0, 4'hF);

        //======================================================================
        begin_test(3, "windowed watchdog");
        apb_write(A_WKICK, KEY_KICK, 4'hF);
        apb_write(A_WWIN, 32'd10, 4'hF);
        apb_write(A_WCTRL, 32'h7, 4'hF);                  // EN|RST|WIN
        apb_write(A_WKICK, KEY_KICK, 4'hF);               // too early
        wait_clk(4);
        apb_read(A_ISTAT);  check("early IRQ bit", rd & 32'h4, 32'h4);
        apb_read(A_WSTAT);  check("still stage 0", rd, 0);
        wait_clk(50);
        apb_write(A_WKICK, KEY_KICK, 4'hF);               // inside window
        wait_clk(3);
        apb_read(A_WCNT);   check("valid kick reloaded counter", (rd >= 17 && rd <= 20), 1);
        apb_write(A_WCTRL, 32'h0, 4'hF);
        apb_write(A_ISTAT, 32'h3F, 4'hF);
        apb_write(A_WWIN, 32'd0, 4'hF);

        //======================================================================
        begin_test(4, "WDT lock");
        apb_write(A_WT1, 32'd30, 4'hF);
        apb_read(A_WT1);    check("T1 written", rd, 30);
        apb_write(A_WCTRL, 32'h23, 4'hF);                 // EN|RST|LOCK
        apb_read(A_WCTRL);  check("LOCK set", rd, 32'h23);
        apb_write(A_WT1, 32'd5, 4'hF);
        check("locked write -> PSLVERR", err, 1);
        apb_read(A_WT1);    check("T1 unchanged", rd, 30);
        apb_write(A_WCTRL, 32'h0, 4'hF);
        check("locked disable -> PSLVERR", err, 1);
        apb_read(A_WCTRL);  check("WDT still enabled", rd, 32'h23);
        do_reset(1'b0);
        apb_read(A_WCTRL);  check("lock cleared by reset", rd, 32'h2);
        apb_read(A_WT1);    check("T1 back to default", rd, 20);

        //======================================================================
        begin_test(5, "heartbeat source, latched and non-latched");
        apb_write(A_HB0, 32'd10, 4'hF);                   // 10 ticks = 40 clk
        apb_write(A_ACT0, 32'h1, 4'hF);                   // src0 = HOLD
        apb_write(A_SEN, 32'h1, 4'hF);
        hb0_run = 1'b1;
        apb_write(A_CTRL, 32'hD, 4'hF);                   // MON_EN
        wait_clk(100);
        check("no action while link alive", fs_action_a, 0);
        hb0_run = 1'b0;
        wait_fs(2'd1, 100);
        apb_read(A_SSTAT);  check("SRC_STAT latched", rd & 32'h1, 1);
        apb_read(A_SLIVE);  check("SRC_LIVE src0",    rd & 32'h1, 1);
        hb0_run = 1'b1;
        wait_clk(20);
        apb_read(A_SLIVE);  check("SRC_LIVE src0 gone", rd & 32'h1, 0);
        check("latched HOLD stays", fs_action_a, 1);
        apb_write(A_SSTAT, 32'h1, 4'hF);
        wait_clk(4);
        check("W1C clears HOLD", fs_action_a, 0);
        apb_write(A_SLAT, 32'h1E, 4'hF);                  // src0 not latched
        hb0_run = 1'b0;
        wait_fs(2'd1, 100);
        hb0_run = 1'b1;
        wait_fs(2'd0, 60);
        apb_write(A_SSTAT, 32'h1, 4'hF);

        //======================================================================
        begin_test(6, "fault input: debounce, KILL, IRQ, clear");
        apb_write(A_DEB, 32'd3, 4'hF);
        apb_write(A_ACT0, 32'h31, 4'hF);                  // src0 HOLD, src2 KILL
        apb_write(A_SEN, 32'h5, 4'hF);
        apb_write(A_SLAT, 32'h1F, 4'hF);
        flt_a[0] = 1'b1; wait_clk(4); flt_a[0] = 1'b0;    // shorter than debounce
        wait_clk(40);
        check("glitch ignored", fs_kill_a, 0);
        flt_a[0] = 1'b1;
        wait_fs(2'd3, 80);
        apb_read(A_STATUS); check("STATUS fs_action", (rd >> 4) & 32'h3, 3);
        flt_a[0] = 1'b0;
        wait_clk(10);
        check("KILL stays latched", fs_kill_a, 1);
        apb_write(A_IEN, 32'h3F, 4'hF);
        wait_clk(3);
        check("irq_o raised", irq_a, 1);
        apb_write(A_ISTAT, 32'h3F, 4'hF);
        wait_clk(4);
        check("irq_o dropped", irq_a, 0);
        apb_write(A_IEN, 32'h0, 4'hF);
        apb_write(A_CMD, KEY_CLEAR, 4'hF);
        wait_fs(2'd0, 20);
        check("fs_kill_o cleared", fs_kill_a, 0);
        apb_read(A_SSTAT);  check("SRC_STAT cleared", rd, 0);

        //======================================================================
        begin_test(7, "arm FSM");
        apb_write(A_AFAIL, 32'h1F, 4'hF);
        thr_a = 1'b1; prearm_a = 2'b00;
        apb_write(A_CMD, KEY_ARM, 4'hF);
        wait_clk(4);
        check("arm rejected (pre-arm)", armed_a, 0);
        apb_read(A_AFAIL);  check("ARM_FAIL PREARM", rd, 32'h1);
        apb_write(A_AFAIL, 32'h1F, 4'hF);
        apb_write(A_PMASK, 32'h2, 4'hF);                  // only check 1 required
        prearm_a = 2'b10;
        apb_write(A_CMD, KEY_ARM, 4'hF);
        wait_armed(1, 10);
        apb_write(A_CMD, KEY_DIS, 4'hF);
        wait_armed(0, 10);
        apb_write(A_PMASK, 32'h3, 4'hF);
        prearm_a = 2'b11;
        apb_write(A_CMD, KEY_ARM, 4'hF);
        wait_armed(1, 10);
        wait_clk(3);
        check("motor_en_o", motor_a, 1);
        apb_read(A_STATUS); check("STATUS armed", rd & 32'h0F, 32'h0D);

        apb_write(A_CMD, 32'hDEAD_0001, 4'hF);            // wrong key
        wait_clk(4);
        apb_read(A_AFAIL);  check("BAD_KEY", rd, 32'h10);
        apb_write(A_AFAIL, 32'h1F, 4'hF);
        apb_write(A_CMD, KEY_DIS, 4'h3);                  // partial strobe
        wait_clk(4);
        check("partial-strobe disarm ignored", armed_a, 1);
        apb_read(A_AFAIL);  check("BAD_KEY again", rd, 32'h10);
        apb_write(A_AFAIL, 32'h1F, 4'hF);

        // HOLD while armed: state FAILSAFE, motors stay on
        hb0_run = 1'b0;
        wait_state(2'b11, 100);
        check("motors on in HOLD", motor_a, 1);
        hb0_run = 1'b1;
        wait_clk(20);
        apb_write(A_SSTAT, 32'h1, 4'hF);
        wait_state(2'b01, 20);

        // KILL from a fault input -> motors off + LOCKOUT
        flt_a[0] = 1'b1;
        wait_state(2'b10, 80);
        check("motor off after KILL", motor_a, 0);
        check("armed off after KILL", armed_a, 0);
        apb_write(A_CMD, KEY_ARM, 4'hF);
        wait_clk(4);
        apb_read(A_AFAIL);  check("LOCKOUT reject", rd & 32'h8, 32'h8);
        apb_write(A_AFAIL, 32'h1F, 4'hF);
        flt_a[0] = 1'b0;
        wait_clk(10);
        apb_write(A_CMD, KEY_CLEAR, 4'hF);
        wait_state(2'b00, 20);
        wait_clk(4);
        check("kill released", fs_kill_a, 0);

        // SW kill
        apb_write(A_CMD, KEY_ARM, 4'hF);
        wait_armed(1, 10);
        apb_write(A_CMD, KEY_KILL, 4'hF);
        wait_state(2'b10, 10);
        wait_clk(2);
        check("motor off after SW kill", motor_a, 0);
        apb_write(A_CMD, KEY_CLEAR, 4'hF);
        wait_state(2'b00, 10);

        // throttle must be low
        thr_a = 1'b0;
        apb_write(A_CMD, KEY_ARM, 4'hF);
        wait_clk(4);
        apb_read(A_AFAIL);  check("THR_NOT_LOW", rd & 32'h4, 32'h4);
        check("not armed with throttle up", armed_a, 0);
        apb_write(A_AFAIL, 32'h1F, 4'hF);
        thr_a = 1'b1;

        // RC switch
        apb_write(A_CTRL, 32'hF, 4'hF);                   // + RC_ARM_EN
        wait_clk(3);
        rc_a = 1'b1;
        wait_armed(1, 10);
        rc_a = 1'b0;
        wait_armed(0, 10);
        apb_write(A_CTRL, 32'hD, 4'hF);

        // auto-disarm
        apb_write(A_AUTO, 32'd5, 4'hF);                   // 5 ticks = 20 clk
        apb_write(A_CMD, KEY_ARM, 4'hF);
        wait_armed(1, 10);
        wait_armed(0, 80);
        apb_write(A_AUTO, 32'd0, 4'hF);

        //======================================================================
        begin_test(8, "RC switch ON at power-up must not arm");
        prearm_a = 2'b11; thr_a = 1'b1;
        do_reset(1'b1);
        apb_write(A_CTRL, 32'hF, 4'hF);
        wait_clk(20);
        check("not armed (switch was ON at boot)", armed_a, 0);
        rc_a = 1'b0; wait_clk(6);
        rc_a = 1'b1;
        wait_armed(1, 10);
        rc_a = 1'b0;
        wait_armed(0, 10);

        //======================================================================
        begin_test(9, "PSLVERR cases and byte strobes");
        apb_write(A_STATUS, 32'h0, 4'hF);   check("write RO STATUS",  err, 1);
        apb_write(12'hF00,  32'h0, 4'hF);   check("write RO CAP",     err, 1);
        apb_read(12'h0A0);                  check("unmapped read",    err, 1);
        apb_read(12'h002);                  check("unaligned read",   err, 1);
        apb_read(12'h108);                  check("HB index 2 OOB",   err, 1);
        apb_read(12'h104);                  check("HB index 1 ok",    err, 0);
        apb_read(A_CMD);                    check("WO reads 0",       rd,  0);
        check("WO read no error", err, 0);
        apb_write(A_PMASK, 32'h0, 4'h0);
        apb_read(A_PMASK);  check("no strobe, no change", rd, 32'h3);
        apb_write(A_PMASK, 32'h1, 4'h1);
        apb_read(A_PMASK);  check("byte strobe write",   rd, 32'h1);
        apb_write(A_PMASK, 32'h3, 4'hF);

        //======================================================================
        begin_test(10, "reset cause survives a WDT reset");
        do_reset(1'b0);
        apb_write(A_CAUSE, 32'h3, 4'hF);
        rst_seen = 1'b0;
        apb_write(A_WCTRL, 32'h3, 4'hF);
        n = 0;
        while (!rst_seen && n < 400) begin @(posedge clk); n = n + 1; end
        check("reset request raised", rst_seen, 1);
        rst_n = 1'b0; wait_clk(3); #1 rst_n = 1'b1; wait_clk(3);   // reset controller
        apb_read(A_CAUSE);  check("cause = WDT only", rd, 32'h2);
        apb_read(A_WCTRL);  check("WDT config reset", rd, 32'h2);
        por_n = 1'b0; rst_n = 1'b0; wait_clk(3);
        #1 por_n = 1'b1; rst_n = 1'b1; wait_clk(3);
        apb_read(A_CAUSE);  check("cause = POR", rd, 32'h1);

        //======================================================================
        begin_test(11, "DUT B: 31 sources, HB[15], strobes");
        tgt = 1'b1;
        apb_read(12'hF00);  check("B CAP",  rd, 32'h4653_0E10);
        apb_read(12'hF04);  check("B CAP2", rd, 32'h1804_0810);
        apb_read(12'hF0C);  check("B CAP3", rd, 32'h0000_A310);
        apb_write(A_ACT0, 32'hFFFF_FFFF, 4'hF);
        apb_write(A_ACT1, 32'hFFFF_FFFF, 4'hF);
        apb_read(A_ACT0);   check("B ACT0", rd, 32'hFFFF_FFFF);
        apb_read(A_ACT1);   check("B ACT1 (sources 16..30)", rd, 32'h3FFF_FFFF);
        apb_write(A_SEN, 32'hFFFF_FFFF, 4'hF);
        apb_read(A_SEN);    check("B SRC_EN 31 bits", rd, 32'h7FFF_FFFF);
        apb_write(12'h13C, 32'h0000_1234, 4'hF);
        apb_read(12'h13C);  check("B HB15", rd, 32'h1234);
        apb_write(A_HB0, 32'h0000_FFFF, 4'hF);
        apb_write(A_HB0, 32'h0000_0000, 4'h1);
        apb_read(A_HB0);    check("B HB0 byte strobe", rd, 32'hFF00);
        apb_read(12'h140);  check("B HB16 OOB", err, 1);
        tgt = 2'd0;

        //======================================================================
        begin_test(12, "DUT C: stripped config, external tick");
        tgt = 2'd2;
        apb_read(12'hF0C);  check("C CAP3", rd, 32'h0000_BC08);
        apb_write(A_TICK, 32'h55, 4'hF);  check("C TICK_DIV write ignored, no error", err, 0);
        apb_read(A_TICK);   check("C TICK_DIV reads 0", rd, 0);
        apb_write(A_WWIN, 32'h5, 4'hF);   check("C WDT_WIN write ignored, no error", err, 0);
        apb_read(A_WWIN);   check("C WDT_WIN reads 0", rd, 0);
        apb_write(A_AUTO, 32'h5, 4'hF);   check("C AUTO_DIS write ignored, no error", err, 0);
        apb_read(A_AUTO);   check("C AUTO_DIS reads 0", rd, 0);
        apb_write(A_HB0, 32'd5, 4'hF);                    // 5 external ticks = 20 clk
        apb_write(A_ACT0, 32'h1, 4'hF);
        apb_write(A_SEN, 32'h1, 4'hF);
        apb_write(A_CTRL, 32'hD, 4'hF);
        n = 0;
        while (fs_action_c !== 2'd1 && n < 100) begin @(posedge clk); n = n + 1; end
        check("C HOLD driven by external tick", fs_action_c, 1);
        check("C HOLD not before ~5 ticks", (n >= 8), 1);
        apb_write(12'h104, 32'd9, 4'hF);                  // HB_SHARED: HB1 aliases HB0
        apb_read(A_HB0);    check("C shared heartbeat timeout aliases", rd, 32'd9);
        tgt = 2'd0;

        //======================================================================
        begin_test(13, "action priority KILL > LAND > HOLD and arm state");
        do_reset(1'b0);
        prearm_a = 2'b11; thr_a = 1'b1;
        apb_write(A_HB0, 32'd10, 4'hF);                   // src0: heartbeat 0, 10 ticks
        apb_write(12'h104, 32'd10, 4'hF);                 // src1: heartbeat 1, 10 ticks
        apb_write(A_ACT0, 32'h39, 4'hF);                  // src0 HOLD, src1 LAND, src2 KILL
        apb_write(A_SEN, 32'h7, 4'hF);
        apb_write(A_SLAT, 32'h18, 4'hF);                  // src0..2 follow the live input
        hb0_run = 1'b1; hb1_run = 1'b1;
        apb_write(A_CTRL, 32'hD, 4'hF);
        wait_clk(60);
        check("no action while both links alive", fs_action_a, 0);
        apb_write(A_CMD, KEY_ARM, 4'hF);
        wait_armed(1, 10);
        hb0_run = 1'b0;
        wait_fs(2'd1, 100);                               // HOLD
        wait_state(2'b11, 20);
        hb1_run = 1'b0;
        wait_fs(2'd2, 100);                               // LAND beats HOLD
        check("LAND is not KILL", fs_kill_a, 0);
        apb_read(A_STATUS); check("STATUS fs_action = LAND", (rd >> 4) & 32'h3, 2);
        check("motors stay on in LAND", motor_a, 1);
        flt_a[0] = 1'b1;
        wait_fs(2'd3, 60);                                // KILL beats LAND
        wait_state(2'b10, 40);                            // KILL_DISARM -> LOCKOUT
        wait_clk(2);
        check("motors off after KILL", motor_a, 0);
        flt_a[0] = 1'b0;
        wait_fs(2'd2, 60);                                // back to LAND (not latched)
        hb1_run = 1'b1;
        wait_fs(2'd1, 60);                                // back to HOLD
        hb0_run = 1'b1;
        wait_fs(2'd0, 60);
        apb_write(A_CMD, KEY_CLEAR, 4'hF);
        wait_state(2'b00, 10);

        //======================================================================
        begin_test(14, "DUT B: sources >= 16 through the IN_SYNC synchroniser");
        do_reset(1'b0);
        tgt = 2'd1;
        apb_write(A_ACT1, 32'h0800_0003, 4'hF);           // src16 KILL, src29 LAND
        apb_write(A_SEN, 32'h2001_0000, 4'hF);            // enable src16 and src29
        apb_write(A_CTRL, 32'hD, 4'hF);                   // MON_EN
        flt_b[13] = 1'b1;                                 // src29, asynchronous input
        wait_fs_b(2'd2, 60);
        apb_read(A_SLIVE);  check("B SRC_LIVE src29", (rd >> 29) & 32'h1, 1);
        flt_b[0] = 1'b1;                                  // src16
        wait_fs_b(2'd3, 60);
        check("B fs_kill_o", fs_kill_b, 1);
        flt_b = 14'd0;
        wait_clk(20);
        check("B KILL latched after inputs drop", fs_action_b, 3);
        apb_read(A_SSTAT);  check("B SRC_STAT src16+src29", rd & 32'h2001_0000, 32'h2001_0000);
        apb_write(A_SSTAT, 32'h2001_0000, 4'hF);
        wait_fs_b(2'd0, 20);
        tgt = 2'd0;

        //======================================================================
        begin_test(15, "watchdog halt");
        do_reset(1'b0);
        halt_a = 1'b1;
        apb_write(A_WCTRL, 32'h13, 4'hF);                 // EN | RST_EN | HALT_EN
        wait_clk(10);
        apb_read(A_WCNT);   check("halted: counter held at T1", rd, 32'd20);
        wait_clk(150);                                    // longer than T1 + T2
        apb_read(A_WCNT);   check("still held", rd, 32'd20);
        apb_read(A_WSTAT);  check("stage 0 while halted", rd, 0);
        halt_a = 1'b0;
        rd = 0; n = 0;
        while (rd[1:0] != 2'd1 && n < 60) begin apb_read(A_WSTAT); n = n + 1; end
        check("runs after halt release", rd[1:0], 1);
        apb_write(A_WCTRL, 32'h0, 4'hF);
        halt_a = 1'b1;                                    // HALT_EN = 0: input ignored
        apb_write(A_WCTRL, 32'h03, 4'hF);
        rd = 0; n = 0;
        while (rd[1:0] != 2'd1 && n < 60) begin apb_read(A_WSTAT); n = n + 1; end
        check("halt ignored when HALT_EN = 0", rd[1:0], 1);
        halt_a = 1'b0;
        apb_write(A_WCTRL, 32'h0, 4'hF);

        //======================================================================
        begin_test(16, "DUT C: WDT_EXP_KILL = 0");
        do_reset(1'b0);
        tgt = 2'd2;
        rst_seen_c = 1'b0;
        apb_write(A_WCTRL, 32'h3, 4'hF);                  // EN | RST_EN
        rd = 0; n = 0;
        while (rd[1:0] != 2'd2 && n < 100) begin apb_read(A_WSTAT); n = n + 1; end
        check("C stage 2 reached", rd[1:0], 2);
        wait_clk(4);
        check("C stage 2 does not force KILL", fs_kill_c, 0);
        check("C no action without a WDT source", fs_action_c, 0);
        check("C reset request still raised", rst_seen_c, 1);
        apb_write(A_ACT0, 32'h80, 4'hF);                  // src3 (watchdog) = LAND
        apb_write(A_SEN, 32'h8, 4'hF);
        wait_fs_c(2'd2, 30);
        check("C WDT source gives LAND, not KILL", fs_kill_c, 0);
        apb_write(A_WKICK, KEY_KICK, 4'hF);
        wait_clk(4);
        apb_read(A_WSTAT);  check("C kick -> stage 0", rd & 32'h3, 0);
        apb_write(A_SSTAT, 32'h8, 4'hF);
        wait_fs_c(2'd0, 20);
        apb_write(A_WCTRL, 32'h0, 4'hF);
        tgt = 2'd0;

        //======================================================================
        begin_test(17, "IRQ_STAT ARM_CHG / ARM_REJ and IRQ_EN masking");
        do_reset(1'b0);
        prearm_a = 2'b11; thr_a = 1'b1;
        apb_write(A_ISTAT, 32'h3F, 4'hF);
        apb_write(A_CMD, KEY_ARM, 4'hF);
        wait_armed(1, 10);
        wait_clk(4);
        apb_read(A_ISTAT);  check("ARM_CHG only", rd, 32'h10);
        apb_write(A_IEN, 32'h20, 4'hF);                   // other bit enabled
        wait_clk(4);
        check("irq masked", irq_a, 0);
        apb_write(A_IEN, 32'h10, 4'hF);
        wait_clk(4);
        check("irq on ARM_CHG", irq_a, 1);
        apb_write(A_IEN, 32'h0, 4'hF);
        apb_write(A_ISTAT, 32'h3F, 4'hF);
        apb_write(A_CMD, KEY_DIS, 4'hF);
        wait_armed(0, 10);
        wait_clk(4);
        apb_read(A_ISTAT);  check("ARM_CHG on disarm", rd, 32'h10);
        apb_write(A_ISTAT, 32'h3F, 4'hF);
        prearm_a = 2'b00;
        apb_write(A_CMD, KEY_ARM, 4'hF);                  // rejected
        wait_clk(6);
        apb_read(A_ISTAT);  check("ARM_REJ only", rd, 32'h20);
        apb_write(A_IEN, 32'h20, 4'hF);
        wait_clk(4);
        check("irq on ARM_REJ", irq_a, 1);
        apb_write(A_IEN, 32'h0, 4'hF);
        apb_write(A_ISTAT, 32'h3F, 4'hF);
        apb_write(A_AFAIL, 32'h1F, 4'hF);
        prearm_a = 2'b11;
        wait_clk(4);
        check("irq cleared", irq_a, 0);

        //======================================================================
        begin_test(18, "DUT D: leanest configuration");
        do_reset(1'b0);
        tgt = 2'd3;
        apb_read(12'hF0C);  check("D CAP3", rd, 32'h0001_4008);
        apb_write(A_TICK, 32'h55, 4'hF);   check("D TICK_DIV write ignored, no error", err, 0);
        apb_read(A_TICK);   check("D TICK_DIV reads 0", rd, 0);
        tick_cnt_d = 0;  wait_clk(40);
        check("D fixed divider ~10 ticks / 40 clk", (tick_cnt_d >= 9 && tick_cnt_d <= 11), 1);
        apb_write(A_IEN, 32'h3F, 4'hF);    check("D IRQ_EN write ignored, no error", err, 0);
        apb_read(A_IEN);    check("D IRQ_EN reads 0", rd, 0);
        apb_read(A_ISTAT);  check("D IRQ_STAT reads 0", rd, 0);
        apb_read(A_AFAIL);  check("D ARM_FAIL reads 0", rd, 0);
        apb_write(A_WKICK, 32'h1234_5678, 4'hF);                 // wrong key: no flag kept
        wait_clk(3);
        apb_read(A_WSTAT);  check("D BAD_KICK flag absent", rd, 0);
        apb_write(A_WT2, 32'h55, 4'hF);    check("D WDT_T2 write ignored, no error", err, 0);
        apb_read(A_WT2);    check("D WDT_T2 reads 0", rd, 0);
        apb_read(A_SLAT);   check("D SRC_LATCH reads all ones", rd, 32'h7);
        apb_write(A_SLAT, 32'h0, 4'hF);
        apb_read(A_SLAT);   check("D SRC_LATCH write ignored", rd, 32'h7);

        // heartbeat: sources are always latched
        apb_write(A_HB0, 32'd5, 4'hF);
        apb_write(A_ACT0, 32'h1, 4'hF);
        apb_write(A_SEN, 32'h1, 4'hF);
        hbd_run = 1'b1;
        apb_write(A_CTRL, 32'hD, 4'hF);
        wait_clk(60);
        check("D no action while link alive", fs_action_d, 0);
        hbd_run = 1'b0;
        wait_fs_d(2'd1, 80);
        hbd_run = 1'b1;
        wait_clk(30);
        check("D latched HOLD stays after the link returns", fs_action_d, 1);
        apb_write(A_SSTAT, 32'h1, 4'hF);
        wait_fs_d(2'd0, 20);

        // watchdog: stage 2 lasts as long as stage 1 (T1 = 10 ticks = 40 clk)
        apb_write(A_WCTRL, 32'h3, 4'hF);
        wait_clk(60);
        apb_read(A_WSTAT);  check("D stage 1 at ~60 clk (T2 = T1, not the reset T2)", rd[1:0], 1);
        rd = 0; n = 0;
        while (rd[1:0] != 2'd2 && n < 60) begin apb_read(A_WSTAT); n = n + 1; end
        check("D stage 2 reached", rd[1:0], 2);
        apb_write(A_WKICK, KEY_KICK, 4'hF);
        apb_write(A_WCTRL, 32'h0, 4'hF);
        check("D irq_o never raised", irq_d, 0);
        tgt = 2'd0;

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
