//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_gpio.v
//  Module      : tb_nexa_gpio
//  Description : Self-checking regression for nexa_apb_gpio, nexa_gpio_bank and
//                nexa_boot_mode. Prints "TB RESULT: PASS" or "TB RESULT: FAIL".
//  DUTs        : A  16 GPIO / 2 boot pins, SYNC_STAGES=2   (instance "dut")
//                B  32 GPIO / 8 boot pins, SYNC_STAGES=3, non-zero reset values,
//                   BOOT_DEFAULT=A5, boot timeout disabled
//                C   1 GPIO / 1 boot pin,  BOOT_STABLE_CYCLES=1
//                D   4 GPIO / 1 boot pin, SYNC_STAGES=8 (post-reset edge arming)
//                bm1..bm3  stand-alone nexa_boot_mode (stable / noisy pins)
//                All four APB DUTs share one master; "tgt" selects the target.
//  Tests       : 1  boot lock timing, default value, latch (A, B, C)
//                2  reset state, reset values, CAP register
//                3  walking-1 on every RW register (16 / 32 / 1 bit widths)
//                4  byte strobes
//                5  SET / CLR / TOG semantics
//                6  read-only registers, PSLVERR, full address-space scan
//                7  APB protocol: ghost accesses, back-to-back transfers
//                8  interrupt matrix: every pin x (level hi/lo, rise, fall, both)
//                9  IEN masking, multi-pin events, partial W1C
//                10 new edge in the same cycle as a clear is not lost
//                11 INT_TYPE / INT_POL switching
//                12 one-cycle pulses, synchroniser and irq latency
//                13 32-bit DUT: bit 31, byte-strobe W1C, 3-stage synchroniser
//                14 1-bit DUT
//                15 standalone boot-mode: glitches, noisy pins, async reset
//                16 reset in the middle of operation, no false edge, relock
//                17 random register stress with a scoreboard
//                18 no false edge after reset with a deep synchroniser (DUT D)
//  Monitors    : pready always 1, no X on key outputs, clear/edge coincidence
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_gpio;

    //--------------------------------------------------------------------------
    // Clock / reset
    //--------------------------------------------------------------------------
    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;                     // 100 MHz

    //--------------------------------------------------------------------------
    // Shared APB master, target select
    //--------------------------------------------------------------------------
    reg         psel = 1'b0, penable = 1'b0, pwrite = 1'b0;
    reg  [11:0] paddr  = 12'd0;
    reg  [31:0] pwdata = 32'd0;
    reg  [3:0]  pstrb  = 4'hF;
    reg  [1:0]  tgt    = 2'd0;                // 0 = A, 1 = B, 2 = C, 3 = D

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
    // DUT A: 16 GPIO, 2 boot pins (defaults)
    //--------------------------------------------------------------------------
    reg  [15:0] gpio_i = 16'h0000;
    wire [15:0] gpio_o, gpio_oe, gpio_pu, gpio_pd;
    reg  [1:0]  boot_pin = 2'b10;
    wire [1:0]  boot_mode;
    wire        boot_ready, irq;

    nexa_apb_gpio #(.NUM_GPIO(16), .BOOT_W(2)) dut (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_a), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_a), .pready(pready_a), .pslverr(pslverr_a),
        .gpio_i(gpio_i), .gpio_o(gpio_o), .gpio_oe_o(gpio_oe),
        .gpio_pu_o(gpio_pu), .gpio_pd_o(gpio_pd),
        .boot_pin_i(boot_pin), .boot_mode_o(boot_mode),
        .boot_ready_o(boot_ready), .irq_o(irq)
    );

    //--------------------------------------------------------------------------
    // DUT B: 32 GPIO, 8 boot pins, 3-stage sync, non-zero reset values
    //--------------------------------------------------------------------------
    reg  [31:0] gpio_i_b = 32'h0;
    wire [31:0] gpio_o_b, gpio_oe_b, gpio_pu_b, gpio_pd_b;
    reg  [7:0]  boot_pin_b = 8'h3C;
    wire [7:0]  boot_mode_b;
    wire        boot_ready_b, irq_b;

    nexa_apb_gpio #(
        .NUM_GPIO(32), .BOOT_W(8), .SYNC_STAGES(3),
        .OUT_RESET(32'h5A5A_A5A5), .DIR_RESET(32'h0000_FFFF),
        .PU_RESET (32'h0000_0001), .PD_RESET (32'h8000_0000),
        .BOOT_STABLE_CYCLES(8), .BOOT_TIMEOUT_CYCLES(0), .BOOT_DEFAULT(8'hA5)
    ) dut_b (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_b), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_b), .pready(pready_b), .pslverr(pslverr_b),
        .gpio_i(gpio_i_b), .gpio_o(gpio_o_b), .gpio_oe_o(gpio_oe_b),
        .gpio_pu_o(gpio_pu_b), .gpio_pd_o(gpio_pd_b),
        .boot_pin_i(boot_pin_b), .boot_mode_o(boot_mode_b),
        .boot_ready_o(boot_ready_b), .irq_o(irq_b)
    );

    //--------------------------------------------------------------------------
    // DUT C: 1 GPIO, 1 boot pin, BOOT_STABLE_CYCLES = 1 (clamped inside)
    //--------------------------------------------------------------------------
    reg         gpio_i_c = 1'b0;
    wire        gpio_o_c, gpio_oe_c, gpio_pu_c, gpio_pd_c;
    reg         boot_pin_c = 1'b1;
    wire        boot_mode_c, boot_ready_c, irq_c;

    nexa_apb_gpio #(
        .NUM_GPIO(1), .BOOT_W(1), .BOOT_STABLE_CYCLES(1), .BOOT_TIMEOUT_CYCLES(0)
    ) dut_c (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_c), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_c), .pready(pready_c), .pslverr(pslverr_c),
        .gpio_i(gpio_i_c), .gpio_o(gpio_o_c), .gpio_oe_o(gpio_oe_c),
        .gpio_pu_o(gpio_pu_c), .gpio_pd_o(gpio_pd_c),
        .boot_pin_i(boot_pin_c), .boot_mode_o(boot_mode_c),
        .boot_ready_o(boot_ready_c), .irq_o(irq_c)
    );

    //--------------------------------------------------------------------------
    // DUT D: 4 GPIO, 8-stage synchroniser (exercises the post-reset edge arming)
    //--------------------------------------------------------------------------
    reg  [3:0]  gpio_i_d = 4'h0;
    wire [3:0]  gpio_o_d, gpio_oe_d, gpio_pu_d, gpio_pd_d;
    reg         boot_pin_d = 1'b0;
    wire        boot_mode_d, boot_ready_d, irq_d;

    nexa_apb_gpio #(
        .NUM_GPIO(4), .BOOT_W(1), .SYNC_STAGES(8), .BOOT_TIMEOUT_CYCLES(0)
    ) dut_d (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_d), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_d), .pready(pready_d), .pslverr(pslverr_d),
        .gpio_i(gpio_i_d), .gpio_o(gpio_o_d), .gpio_oe_o(gpio_oe_d),
        .gpio_pu_o(gpio_pu_d), .gpio_pd_o(gpio_pd_d),
        .boot_pin_i(boot_pin_d), .boot_mode_o(boot_mode_d),
        .boot_ready_o(boot_ready_d), .irq_o(irq_d)
    );

    //--------------------------------------------------------------------------
    // Stand-alone boot-mode blocks (own reset "rb_n")
    //--------------------------------------------------------------------------
    reg        rb_n     = 1'b0;
    reg        noisy_en = 1'b0;
    reg  [1:0] bm1_pin = 2'b00, bm2_pin = 2'b00, bm3_pin = 2'b00;
    wire [1:0] bm1_raw, bm1_mode, bm2_raw, bm2_mode, bm3_raw, bm3_mode;
    wire       bm1_ready, bm1_tmo, n_ready, n_tmo, bm3_ready, bm3_tmo;

    nexa_boot_mode #(.BOOT_W(2), .STABLE_CYCLES(16), .TIMEOUT_CYCLES(5000)) bm1 (
        .clk(clk), .rst_n(rb_n), .boot_pin_i(bm1_pin), .boot_raw_o(bm1_raw),
        .boot_mode_o(bm1_mode), .boot_ready_o(bm1_ready), .boot_timeout_o(bm1_tmo));

    nexa_boot_mode #(.BOOT_W(2), .STABLE_CYCLES(16), .TIMEOUT_CYCLES(200)) bm2 (
        .clk(clk), .rst_n(rb_n), .boot_pin_i(bm2_pin), .boot_raw_o(bm2_raw),
        .boot_mode_o(bm2_mode), .boot_ready_o(n_ready), .boot_timeout_o(n_tmo));

    nexa_boot_mode #(.BOOT_W(2), .STABLE_CYCLES(16), .TIMEOUT_CYCLES(0)) bm3 (
        .clk(clk), .rst_n(rb_n), .boot_pin_i(bm3_pin), .boot_raw_o(bm3_raw),
        .boot_mode_o(bm3_mode), .boot_ready_o(bm3_ready), .boot_timeout_o(bm3_tmo));

    always @(posedge clk) if (noisy_en) begin       // never stable
        bm2_pin <= bm2_pin + 2'd1;
        bm3_pin <= bm3_pin + 2'd1;
    end

    //--------------------------------------------------------------------------
    // Register offsets
    //--------------------------------------------------------------------------
    localparam [11:0] R_DIN   = 12'h000, R_DOUT  = 12'h004, R_DSET  = 12'h008,
                      R_DCLR  = 12'h00C, R_DTOG  = 12'h010, R_DIR   = 12'h014,
                      R_PU    = 12'h018, R_PD    = 12'h01C, R_IEN   = 12'h020,
                      R_ITYPE = 12'h024, R_IPOL  = 12'h028, R_IBOTH = 12'h02C,
                      R_ISTAT = 12'h030, R_IMASK = 12'h034, R_BMODE = 12'h040,
                      R_BRAW  = 12'h044, R_BSTAT = 12'h048, R_CAP   = 12'h04C;

    //--------------------------------------------------------------------------
    // Bookkeeping
    //--------------------------------------------------------------------------
    integer    err_cnt = 0;
    integer    chk_cnt = 0;
    integer    test_id = 0;
    integer    coinc_cnt = 0;
    reg [31:0] rd;
    reg        err;

    task check(input [399:0] name, input [31:0] got, input [31:0] exp);
        begin
            chk_cnt = chk_cnt + 1;
            if (got !== exp) begin
                err_cnt = err_cnt + 1;
                $display("[%0t] FAIL (test %0d, tgt %0d, addr 0x%03h) %0s : got 0x%08h, expected 0x%08h",
                         $time, test_id, tgt, paddr, name, got, exp);
            end
        end
    endtask

    task begin_test(input integer id, input [399:0] name);
        begin
            test_id = id;
            $display("[TEST %0d] %0s", id, name);
        end
    endtask

    //--------------------------------------------------------------------------
    // APB tasks (use the current "tgt")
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

    // write immediately followed by a read, no idle cycle in between
    task b2b_wr_rd(input [11:0] a, input [31:0] d);
        begin
            @(posedge clk); #1;
            psel = 1'b1; penable = 1'b0; pwrite = 1'b1;
            paddr = a; pwdata = d; pstrb = 4'hF;
            @(posedge clk); #1;
            penable = 1'b1;
            @(posedge clk); #1;                 // next SETUP right after ACCESS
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

    // synchronous release of the global reset
    task do_reset(input integer n);
        begin
            @(posedge clk); #1 rst_n = 1'b0;
            wait_clk(n);
            #1 rst_n = 1'b1;
        end
    endtask

    task setpin(input integer p, input v);
        begin
            @(posedge clk); #1;
            if (v) gpio_i = gpio_i |  (16'd1 << p);
            else   gpio_i = gpio_i & ~(16'd1 << p);
        end
    endtask

    //--------------------------------------------------------------------------
    // Monitors
    //--------------------------------------------------------------------------
    // pready must always be 1
    always @(posedge clk) if (rst_n && pready !== 1'b1) begin
        err_cnt = err_cnt + 1;
        $display("[%0t] FAIL MON pready is not 1", $time);
    end

    // no X on key outputs while out of reset
    always @(negedge clk) if (rst_n) begin
        if ((^{irq, irq_b, irq_c, boot_ready, boot_ready_b, boot_ready_c,
               gpio_o, gpio_oe, gpio_pu, gpio_pd, gpio_o_b, gpio_oe_b,
               gpio_o_c, gpio_oe_c, boot_mode, boot_mode_b, boot_mode_c,
               pslverr_a, pslverr_b, pslverr_c, pslverr_d, irq_d})  === 1'bx) begin
            err_cnt = err_cnt + 1;
            $display("[%0t] FAIL MON X on a key output", $time);
        end
    end

    // an edge arriving in the same cycle as a W1C must not be lost
    reg [15:0] c_q = 16'd0;
    always @(posedge clk) begin
        if (|c_q) begin
            chk_cnt = chk_cnt + 1;
            if ((dut.u_bank.sticky_q & c_q) != c_q) begin
                err_cnt = err_cnt + 1;
                $display("[%0t] FAIL MON edge lost in the same cycle as W1C (mask 0x%04h)", $time, c_q);
            end
            coinc_cnt = coinc_cnt + 1;
        end
        c_q <= rst_n ? (dut.u_bank.edge_ev & dut.u_bank.int_clr_i & dut.u_bank.int_type_i)
                     : 16'd0;
    end

    //--------------------------------------------------------------------------
    // Helpers for the tests
    //--------------------------------------------------------------------------
    function mapped(input integer idx);          // word index = addr[11:2]
        mapped = (idx >= 0 && idx <= 13) || (idx >= 16 && idx <= 19);
    endfunction

    function ro_reg(input integer idx);
        ro_reg = (idx == 0) || (idx == 13) || (idx >= 16 && idx <= 19);
    endfunction

    function [31:0] smask(input [3:0] s);
        smask = {{8{s[3]}}, {8{s[2]}}, {8{s[1]}}, {8{s[0]}}};
    endfunction

    task walk(input [11:0] a, input integer nbits);
        integer b; reg [31:0] v, mk;
        begin
            mk = (nbits == 32) ? 32'hFFFF_FFFF : ((32'd1 << nbits) - 1);
            for (b = 0; b < nbits; b = b + 1) begin
                v = 32'd1 << b;
                apb_write(a, v, 4'hF); apb_read(a); check("walking one", rd, v);
            end
            apb_write(a, 32'hFFFF_FFFF, 4'hF); apb_read(a); check("write all ones", rd, mk);
            apb_write(a, 32'h0, 4'hF);         apb_read(a); check("write zero", rd, 0);
        end
    endtask

    task walk_all(input integer nbits);
        begin
            walk(R_DOUT, nbits);  walk(R_DIR, nbits);   walk(R_PU, nbits);
            walk(R_PD, nbits);    walk(R_IEN, nbits);   walk(R_ITYPE, nbits);
            walk(R_IPOL, nbits);  walk(R_IBOTH, nbits);
        end
    endtask

    // configure one pin of DUT A as the only interrupt source
    task cfg_pin(input integer p, input ty, input pol, input both);
        begin
            tgt = 0;
            apb_write(R_IEN,   32'h0, 4'hF);
            apb_write(R_ITYPE, {31'd0, ty}   << p, 4'hF);
            apb_write(R_IPOL,  {31'd0, pol}  << p, 4'hF);
            apb_write(R_IBOTH, {31'd0, both} << p, 4'hF);
            apb_write(R_ISTAT, 32'hFFFF_FFFF, 4'hF);          // drop stale sticky bits
            apb_write(R_IEN,   32'd1 << p, 4'hF);
            wait_clk(6);
        end
    endtask

    task clean_a;
        begin
            tgt = 0;
            apb_write(R_IEN, 0, 4'hF); apb_write(R_ITYPE, 0, 4'hF);
            apb_write(R_IPOL, 0, 4'hF); apb_write(R_IBOTH, 0, 4'hF);
            apb_write(R_ISTAT, 32'hFFFF_FFFF, 4'hF);
            gpio_i = 16'h0000;
            wait_clk(6);
        end
    endtask

    task pin_matrix(input integer p);
        reg [31:0] bit_p;
        begin
            tgt = 0; bit_p = 32'd1 << p;
            // ---- level high
            clean_a; cfg_pin(p, 0, 1, 0);
            check("lvl-hi idle", irq, 0);
            setpin(p, 1); wait_clk(6);
            check("lvl-hi irq", irq, 1);
            apb_read(R_ISTAT); check("lvl-hi STAT", rd & bit_p, bit_p);
            apb_read(R_IMASK); check("lvl-hi MASKED", rd, bit_p);
            apb_write(R_ISTAT, bit_p, 4'hF); wait_clk(4);
            check("lvl-hi W1C no effect", irq, 1);
            setpin(p, 0); wait_clk(6); check("lvl-hi released", irq, 0);
            // ---- level low
            clean_a; setpin(p, 1); cfg_pin(p, 0, 0, 0);
            check("lvl-lo idle", irq, 0);
            setpin(p, 0); wait_clk(6); check("lvl-lo irq", irq, 1);
            setpin(p, 1); wait_clk(6); check("lvl-lo released", irq, 0);
            // ---- rising edge
            clean_a; cfg_pin(p, 1, 1, 0);
            check("rise idle", irq, 0);
            setpin(p, 1); wait_clk(6); check("rise irq", irq, 1);
            setpin(p, 0); wait_clk(6); check("rise sticky", irq, 1);
            apb_write(R_ISTAT, bit_p, 4'hF); wait_clk(4); check("rise W1C", irq, 0);
            apb_read(R_ISTAT); check("rise STAT cleared", rd & bit_p, 0);
            setpin(p, 1); wait_clk(6); check("rise again", irq, 1);
            apb_write(R_ISTAT, bit_p, 4'hF); wait_clk(4);
            setpin(p, 0); wait_clk(6); check("rise ignores fall", irq, 0);
            // ---- falling edge
            clean_a; setpin(p, 1); cfg_pin(p, 1, 0, 0);
            check("fall idle", irq, 0);
            setpin(p, 0); wait_clk(6); check("fall irq", irq, 1);
            apb_write(R_ISTAT, bit_p, 4'hF); wait_clk(4); check("fall W1C", irq, 0);
            setpin(p, 1); wait_clk(6); check("fall ignores rise", irq, 0);
            // ---- both edges
            clean_a; cfg_pin(p, 1, 0, 1);
            setpin(p, 1); wait_clk(6); check("both rise", irq, 1);
            apb_write(R_ISTAT, bit_p, 4'hF); wait_clk(4); check("both clr 1", irq, 0);
            setpin(p, 0); wait_clk(6); check("both fall", irq, 1);
            apb_write(R_ISTAT, bit_p, 4'hF); wait_clk(4); check("both clr 2", irq, 0);
            clean_a;
        end
    endtask

    //--------------------------------------------------------------------------
    // Test sequence
    //--------------------------------------------------------------------------
    integer i, k, p, lat, lat_a, lat_b, lat_c, n, found;
    integer idx;
    reg [31:0] v32;

    // random stress state
    integer    seed = 32'hC0FFEE;
    reg [31:0] m [0:7];
    reg [31:0] r, rdata_r;
    reg [3:0]  st;
    integer    op, ri;

    function [11:0] raddr(input integer j);
        case (j)
            0: raddr = R_DOUT;  1: raddr = R_DIR;   2: raddr = R_PU;
            3: raddr = R_PD;    4: raddr = R_IEN;   5: raddr = R_ITYPE;
            6: raddr = R_IPOL;  default: raddr = R_IBOTH;
        endcase
    endfunction

    initial begin
        gpio_i = 16'h0008;
        wait_clk(5);
        #1 rst_n = 1'b1;
        rb_n = 1'b1;

        //======================================================================
        begin_test(1, "boot lock timing, default value, latch");
        boot_pin = 2'b10; boot_pin_b = 8'h3C; boot_pin_c = 1'b1;
        do_reset(3);
        lat_a = 0; lat_b = 0; lat_c = 0;
        for (i = 1; i <= 100; i = i + 1) begin
            @(posedge clk); #2;
            if (i == 3) begin
                check("A not ready yet",     boot_ready,   0);
                check("A default mode",      boot_mode,    0);
                check("B not ready yet",     boot_ready_b, 0);
                check("B BOOT_DEFAULT",      boot_mode_b,  8'hA5);
            end
            if (boot_ready   && lat_a == 0) lat_a = i;
            if (boot_ready_b && lat_b == 0) lat_b = i;
            if (boot_ready_c && lat_c == 0) lat_c = i;
        end
        check("A lock latency in range", (lat_a >= 16 && lat_a <= 30), 1);
        check("B lock latency in range", (lat_b >= 8  && lat_b <= 25), 1);
        check("C lock latency in range", (lat_c >= 4  && lat_c <= 15), 1);
        check("A mode",  boot_mode,   2'b10);
        check("B mode",  boot_mode_b, 8'h3C);
        check("C mode (stable clamp)", boot_mode_c, 1'b1);
        boot_pin = 2'b01; boot_pin_b = 8'hFF; boot_pin_c = 1'b0;     // after lock
        wait_clk(30);
        check("A mode latched",  boot_mode,   2'b10);
        check("B mode latched",  boot_mode_b, 8'h3C);
        check("C mode latched",  boot_mode_c, 1'b1);
        tgt = 0; apb_read(R_BMODE); check("A BOOT_MODE", rd, 2);
                 apb_read(R_BRAW);  check("A BOOT_RAW",  rd, 1);
                 apb_read(R_BSTAT); check("A BOOT_STAT", rd, 1);
        tgt = 1; apb_read(R_BMODE); check("B BOOT_MODE", rd, 32'h3C);
                 apb_read(R_BRAW);  check("B BOOT_RAW",  rd, 32'hFF);
                 apb_read(R_BSTAT); check("B BOOT_STAT", rd, 1);
        tgt = 2; apb_read(R_BMODE); check("C BOOT_MODE", rd, 1);
                 apb_read(R_BRAW);  check("C BOOT_RAW",  rd, 0);

        //======================================================================
        begin_test(2, "reset state, reset values, CAP");
        tgt = 0;
        apb_read(R_CAP);  check("A CAP",   rd, 32'h4750_0210); check("A no err", err, 0);
        apb_read(R_DOUT); check("A DOUT",  rd, 0);
        apb_read(R_DIR);  check("A DIR",   rd, 0);
        apb_read(R_PU);   check("A PU",    rd, 0);
        apb_read(R_PD);   check("A PD",    rd, 0);
        apb_read(R_IEN);  check("A IEN",   rd, 0);
        apb_read(R_ITYPE);check("A ITYPE", rd, 0);
        apb_read(R_IPOL); check("A IPOL",  rd, 0);
        apb_read(R_IBOTH);check("A IBOTH", rd, 0);
        check("A gpio_oe", gpio_oe, 0); check("A gpio_pu", gpio_pu, 0); check("A gpio_pd", gpio_pd, 0);
        tgt = 1;
        apb_read(R_CAP);  check("B CAP",   rd, 32'h4750_0820);
        apb_read(R_DOUT); check("B DOUT",  rd, 32'h5A5A_A5A5);
        apb_read(R_DIR);  check("B DIR",   rd, 32'h0000_FFFF);
        apb_read(R_PU);   check("B PU",    rd, 32'h0000_0001);
        apb_read(R_PD);   check("B PD",    rd, 32'h8000_0000);
        check("B gpio_o",  gpio_o_b,  32'h5A5A_A5A5);
        check("B gpio_oe", gpio_oe_b, 32'h0000_FFFF);
        check("B gpio_pu", gpio_pu_b, 32'h0000_0001);
        check("B gpio_pd", gpio_pd_b, 32'h8000_0000);
        tgt = 2;
        apb_read(R_CAP);  check("C CAP",   rd, 32'h4750_0101);
        apb_read(R_DOUT); check("C DOUT",  rd, 0);

        //======================================================================
        begin_test(3, "walking-1 on all RW registers (A 16b, B 32b, C 1b)");
        tgt = 0; walk_all(16);
        check("A pads after walk", {gpio_o, gpio_oe, gpio_pu, gpio_pd}, 64'd0);
        tgt = 1; walk_all(32);
        tgt = 2; walk_all(1);

        //======================================================================
        begin_test(4, "byte strobes");
        tgt = 1;
        apb_write(R_DOUT, 32'h0, 4'hF);
        apb_write(R_DOUT, 32'hFFFF_FFFF, 4'b0001); apb_read(R_DOUT); check("strobe b0", rd, 32'h0000_00FF);
        apb_write(R_DOUT, 32'hFFFF_FFFF, 4'b0010); apb_read(R_DOUT); check("strobe b1", rd, 32'h0000_FFFF);
        apb_write(R_DOUT, 32'hFFFF_FFFF, 4'b0100); apb_read(R_DOUT); check("strobe b2", rd, 32'h00FF_FFFF);
        apb_write(R_DOUT, 32'hFFFF_FFFF, 4'b1000); apb_read(R_DOUT); check("strobe b3", rd, 32'hFFFF_FFFF);
        apb_write(R_DOUT, 32'h0,         4'b0101); apb_read(R_DOUT); check("strobe 0101", rd, 32'hFF00_FF00);
        apb_write(R_DOUT, 32'h1234_5678, 4'b0000); apb_read(R_DOUT); check("strobe 0000", rd, 32'hFF00_FF00);
        apb_write(R_DIR,  32'hFFFF_FFFF, 4'b1000); apb_read(R_DIR);  check("DIR strobe b3", rd, 32'hFF00_0000);
        check("pad follows strobe", gpio_oe_b, 32'hFF00_0000);
        apb_write(R_DIR, 0, 4'hF); apb_write(R_DOUT, 0, 4'hF);
        tgt = 0;                                       // 16-bit DUT: upper strobes harmless
        apb_write(R_DOUT, 32'hFFFF_FFFF, 4'b1100); apb_read(R_DOUT); check("A upper strobes ignored", rd, 0);
        apb_write(R_DOUT, 32'hFFFF_FFFF, 4'b0010); apb_read(R_DOUT); check("A strobe b1", rd, 32'h0000_FF00);
        apb_write(R_DOUT, 0, 4'hF);

        //======================================================================
        begin_test(5, "SET / CLR / TOG");
        tgt = 1;
        apb_write(R_DOUT, 32'h0000_00F0, 4'hF);
        apb_write(R_DSET, 32'h0000_0F00, 4'hF); apb_read(R_DOUT); check("SET adds",     rd, 32'h0000_0FF0);
        apb_write(R_DSET, 32'h0000_0F00, 4'hF); apb_read(R_DOUT); check("SET idempotent", rd, 32'h0000_0FF0);
        apb_write(R_DCLR, 32'h0000_00FF, 4'hF); apb_read(R_DOUT); check("CLR removes",  rd, 32'h0000_0F00);
        apb_write(R_DCLR, 32'h0000_00FF, 4'hF); apb_read(R_DOUT); check("CLR idempotent", rd, 32'h0000_0F00);
        apb_write(R_DTOG, 32'h0000_0F0F, 4'hF); apb_read(R_DOUT); check("TOG flips",    rd, 32'h0000_000F);
        apb_write(R_DTOG, 32'h0000_0F0F, 4'hF); apb_read(R_DOUT); check("TOG twice",    rd, 32'h0000_0F00);
        apb_write(R_DSET, 32'h8000_0000, 4'hF); apb_read(R_DOUT); check("SET bit31",    rd, 32'h8000_0F00);
        apb_write(R_DSET, 32'hFFFF_FFFF, 4'b0001); apb_read(R_DOUT); check("SET strobe", rd, 32'h8000_0FFF);
        apb_write(R_DCLR, 32'hFFFF_FFFF, 4'b1000); apb_read(R_DOUT); check("CLR strobe", rd, 32'h0000_0FFF);
        apb_write(R_DTOG, 32'hFFFF_FFFF, 4'b0010); apb_read(R_DOUT); check("TOG strobe", rd, 32'h0000_F0FF);
        apb_read(R_DSET); check("SET reads DATA_OUT", rd, 32'h0000_F0FF);
        apb_read(R_DCLR); check("CLR reads DATA_OUT", rd, 32'h0000_F0FF);
        apb_read(R_DTOG); check("TOG reads DATA_OUT", rd, 32'h0000_F0FF);
        check("pad follows", gpio_o_b, 32'h0000_F0FF);
        apb_write(R_DOUT, 0, 4'hF);
        tgt = 0;
        apb_write(R_DSET, 32'hFFFF_FFFF, 4'hF); apb_read(R_DOUT); check("A SET all", rd, 32'h0000_FFFF);
        apb_write(R_DTOG, 32'hFFFF_FFFF, 4'hF); apb_read(R_DOUT); check("A TOG all", rd, 0);

        //======================================================================
        begin_test(6, "read-only regs, PSLVERR, address-space scan");
        tgt = 0;
        v32 = 32'h0;
        for (idx = 0; idx < 1024; idx = idx + 1) begin
            apb_read(idx * 4);
            check("scan read err",  err, !mapped(idx));
            if (!mapped(idx)) check("scan read data", rd, 0);
            apb_write(idx * 4, 32'h0, 4'hF);
            check("scan write err", err, (!mapped(idx)) || ro_reg(idx));
        end
        // non-zero data to every RO register: error and no state change
        apb_write(R_DOUT, 32'h0000_00A5, 4'hF);
        gpio_i = 16'h0008; wait_clk(6);
        for (idx = 0; idx < 20; idx = idx + 1) begin
            if (mapped(idx) && ro_reg(idx)) begin
                apb_write(idx * 4, 32'hFFFF_FFFF, 4'hF);
                check("RO write err", err, 1);
            end
        end
        apb_read(R_DIN);  check("DIN unchanged",  rd, 32'h0008);
        apb_read(R_DOUT); check("DOUT unchanged", rd, 32'h00A5);
        apb_read(R_CAP);  check("CAP unchanged",  rd, 32'h4750_0210);
        apb_read(R_BMODE);check("BMODE unchanged",rd, 2);
        apb_write(R_DOUT, 0, 4'hF);
        apb_read(12'hFFC); check("top address err", err, 1);
        tgt = 1; apb_read(12'h800); check("B 0x800 err", err, 1);
        tgt = 2; apb_read(12'h0F0); check("C 0x0F0 err", err, 1);
        tgt = 0; gpio_i = 16'h0000;

        //======================================================================
        begin_test(7, "APB protocol: ghost accesses, back-to-back");
        tgt = 0;
        // access phase without a setup phase must not write
        @(posedge clk); #1 psel = 1'b0; penable = 1'b1; pwrite = 1'b1; paddr = R_DOUT; pwdata = 32'hFFFF; pstrb = 4'hF;
        wait_clk(3); #1 penable = 1'b0; pwrite = 1'b0;
        apb_read(R_DOUT); check("no write without psel", rd, 0);
        // setup phase alone (aborted) must not write
        @(posedge clk); #1 psel = 1'b1; penable = 1'b0; pwrite = 1'b1; paddr = R_DOUT; pwdata = 32'hFFFF; pstrb = 4'hF;
        @(posedge clk); #1 psel = 1'b0; pwrite = 1'b0;
        wait_clk(2);
        apb_read(R_DOUT); check("no write on setup only", rd, 0);
        // back-to-back write then read
        b2b_wr_rd(R_DOUT, 32'h0000_1234); check("b2b DOUT", rd, 32'h0000_1234);
        b2b_wr_rd(R_DIR,  32'h0000_00F0); check("b2b DIR",  rd, 32'h0000_00F0);
        b2b_wr_rd(R_PU,   32'h0000_FFFF); check("b2b PU",   rd, 32'h0000_FFFF);
        b2b_wr_rd(R_DSET, 32'h0000_0001); check("b2b SET reads DATA_OUT", rd, 32'h0000_1235);
        apb_write(R_DOUT, 0, 4'hF); apb_write(R_DIR, 0, 4'hF); apb_write(R_PU, 0, 4'hF);
        // write-write-read with an interleaved register
        apb_write(R_DOUT, 32'h1111, 4'hF); apb_write(R_PD, 32'h2222, 4'hF);
        apb_read(R_DOUT); check("interleave DOUT", rd, 32'h1111);
        apb_read(R_PD);   check("interleave PD",   rd, 32'h2222);
        apb_write(R_DOUT, 0, 4'hF); apb_write(R_PD, 0, 4'hF);

        //======================================================================
        begin_test(8, "interrupt matrix, every pin x 5 modes");
        for (p = 0; p < 16; p = p + 1) pin_matrix(p);

        //======================================================================
        begin_test(9, "IEN masking, multi-pin events, partial W1C");
        tgt = 0; gpio_i = 16'h0000;
        apb_write(R_ITYPE, 32'h0222, 4'hF); apb_write(R_IPOL, 32'h0222, 4'hF);
        apb_write(R_IBOTH, 0, 4'hF);        apb_write(R_IEN, 0, 4'hF);
        wait_clk(4);
        @(posedge clk); #1 gpio_i = 16'h0222; wait_clk(6);
        apb_read(R_ISTAT); check("STAT set while IEN=0", rd & 32'h0222, 32'h0222);
        apb_read(R_IMASK); check("MASKED empty",          rd & 32'h0222, 0);
        check("irq masked off", irq, 0);
        apb_write(R_IEN, 32'h0222, 4'hF); wait_clk(4);
        check("irq after enable", irq, 1);
        apb_read(R_IMASK); check("MASKED 0x222", rd & 32'h0222, 32'h0222);
        apb_write(R_ISTAT, 32'h0002, 4'hF); wait_clk(4);
        apb_read(R_ISTAT); check("bit1 cleared only", rd & 32'h0222, 32'h0220);
        check("irq still 1", irq, 1);
        apb_write(R_ISTAT, 32'hFFFF, 4'b0010); wait_clk(4);          // byte1 only -> bit 9
        apb_read(R_ISTAT); check("byte-strobe W1C", rd & 32'h0222, 32'h0020);
        check("irq still 1 (bit5)", irq, 1);
        apb_write(R_ISTAT, 32'hFFFF, 4'b0001); wait_clk(4);          // byte0 -> bit 5
        check("irq 0 after last W1C", irq, 0);
        clean_a;

        //======================================================================
        begin_test(10, "edge in the same cycle as W1C is not lost");
        tgt = 0; gpio_i = 16'h0000;
        cfg_pin(4, 1, 0, 1);                                         // both edges
        for (k = 0; k <= 16; k = k + 1) begin
            setpin(4, 0); wait_clk(6);
            apb_write(R_ISTAT, 32'h10, 4'hF); wait_clk(3);
            setpin(4, 1); wait_clk(6);                               // sticky set
            fork
                apb_write(R_ISTAT, 32'h10, 4'hF);
                begin #(k * 5); gpio_i[4] = 1'b0; end                // new edge, sweeping offset
            join
            wait_clk(8);
        end
        check("coincidence was exercised", (coinc_cnt >= 1), 1);
        clean_a;

        //======================================================================
        begin_test(11, "INT_TYPE / INT_POL switching");
        tgt = 0; gpio_i = 16'h0000;
        cfg_pin(6, 1, 1, 0);                                         // rising edge
        setpin(6, 1); wait_clk(6);
        apb_read(R_ISTAT); check("edge sticky set", rd & 32'h40, 32'h40);
        apb_write(R_ITYPE, 32'h0, 4'hF);                             // -> level, pol 1: live
        apb_write(R_IPOL,  32'h0, 4'hF);                             // level-low, pin high -> 0
        wait_clk(4);
        apb_read(R_ISTAT); check("level view, pin high/low-active", rd & 32'h40, 0);
        apb_write(R_ITYPE, 32'h40, 4'hF);                            // back to edge
        apb_write(R_IPOL,  32'h40, 4'hF);
        wait_clk(4);
        apb_read(R_ISTAT); check("old sticky was dropped", rd & 32'h40, 0);
        check("irq quiet after switch", irq, 0);
        setpin(6, 0); wait_clk(6); setpin(6, 1); wait_clk(6);
        check("new edge works", irq, 1);
        apb_write(R_ISTAT, 32'h40, 4'hF); wait_clk(4);
        // polarity flip on an active level interrupt
        setpin(6, 1);
        apb_write(R_ITYPE, 0, 4'hF);                                 // level, pol 1 (high)
        apb_write(R_IEN,   32'h40, 4'hF); wait_clk(6);
        check("level-high active", irq, 1);
        apb_write(R_IPOL,  0, 4'hF); wait_clk(6);
        check("pol flip releases", irq, 0);
        clean_a;

        //======================================================================
        begin_test(12, "one-cycle pulses, synchroniser and irq latency");
        tgt = 0; gpio_i = 16'h0000;
        cfg_pin(7, 1, 1, 0);                                         // rising only
        @(posedge clk); #1 gpio_i[7] = 1'b1;
        @(posedge clk); #1 gpio_i[7] = 1'b0;                         // exactly one clock wide
        wait_clk(6);
        apb_read(R_ISTAT); check("1-cycle pulse captured", rd & 32'h80, 32'h80);
        check("1-cycle pulse irq", irq, 1);
        clean_a;
        // irq latency, level-high on pin 8
        cfg_pin(8, 0, 1, 0);
        @(posedge clk); #1 gpio_i[8] = 1'b1;
        lat = 0; found = 0;
        while (!found && lat < 20) begin
            @(posedge clk); #1; lat = lat + 1;
            if (irq === 1'b1) found = 1;
        end
        check("A irq latency (cycles)", lat, 3);
        clean_a;
        // synchroniser depth: DUT A = 2 stages, DUT B = 3 stages
        @(posedge clk); #1 gpio_i[2] = 1'b1;
        lat = 0; found = 0;
        while (!found && lat < 20) begin
            @(posedge clk); #1; lat = lat + 1;
            if (dut.din_w[2] === 1'b1) found = 1;
        end
        check("A sync depth", lat, 2);
        gpio_i = 16'h0000; wait_clk(6);
        @(posedge clk); #1 gpio_i_b[0] = 1'b1;
        lat = 0; found = 0;
        while (!found && lat < 20) begin
            @(posedge clk); #1; lat = lat + 1;
            if (dut_b.din_w[0] === 1'b1) found = 1;
        end
        check("B sync depth", lat, 3);
        gpio_i_b = 32'h0; wait_clk(8);

        //======================================================================
        begin_test(13, "32-bit DUT: bit 31, byte-strobe W1C, DATA_IN");
        tgt = 1;
        gpio_i_b = 32'hA5C3_0FF0; wait_clk(8);
        apb_read(R_DIN); check("B DATA_IN", rd, 32'hA5C3_0FF0);
        gpio_i_b = 32'h0; wait_clk(8);
        apb_write(R_DOUT, 32'h0, 4'hF);
        apb_write(R_DSET, 32'h8000_0001, 4'hF); check("B pad bit31/0", gpio_o_b, 32'h8000_0001);
        apb_write(R_DIR,  32'h8000_0000, 4'hF); check("B oe bit31", gpio_oe_b, 32'h8000_0000);
        apb_write(R_DIR,  32'h0, 4'hF);
        apb_write(R_IEN, 0, 4'hF);
        apb_write(R_ITYPE, 32'hFFFF_FFFF, 4'hF); apb_write(R_IPOL, 32'h8000_0000, 4'hF);
        apb_write(R_IEN,   32'hFFFF_FFFF, 4'hF); wait_clk(6);
        check("B quiet", irq_b, 0);
        @(posedge clk); #1 gpio_i_b[31] = 1'b1; wait_clk(8);
        check("B bit31 rising irq", irq_b, 1);
        apb_read(R_ISTAT); check("B STAT bit31", rd, 32'h8000_0000);
        apb_write(R_ISTAT, 32'hFFFF_FFFF, 4'b0111); wait_clk(4);     // byte3 not strobed
        check("B W1C needs byte3 strobe", irq_b, 1);
        apb_write(R_ISTAT, 32'hFFFF_FFFF, 4'b1000); wait_clk(4);
        check("B W1C byte3 clears", irq_b, 0);
        @(posedge clk); #1 gpio_i_b[0] = 1'b1; wait_clk(8);          // rising on bit0: pol 0 = falling only
        check("B bit0 rising ignored (falling cfg)", irq_b, 0);
        @(posedge clk); #1 gpio_i_b[0] = 1'b0; wait_clk(8);
        check("B bit0 falling irq", irq_b, 1);
        apb_write(R_ISTAT, 32'hFFFF_FFFF, 4'hF); wait_clk(4);
        apb_write(R_IEN, 0, 4'hF); apb_write(R_ITYPE, 0, 4'hF); apb_write(R_IPOL, 0, 4'hF);
        gpio_i_b = 32'h0; wait_clk(8);
        apb_write(R_ISTAT, 32'hFFFF_FFFF, 4'hF);

        //======================================================================
        begin_test(14, "1-bit DUT");
        tgt = 2;
        apb_write(R_DOUT, 32'hFFFF_FFFF, 4'hF); apb_read(R_DOUT); check("C DOUT=1", rd, 1);
        check("C pad", gpio_o_c, 1);
        apb_write(R_DTOG, 32'h1, 4'hF); apb_read(R_DOUT); check("C TOG", rd, 0);
        apb_write(R_DIR, 32'hFFFF_FFFF, 4'hF); check("C oe", gpio_oe_c, 1);
        apb_write(R_DIR, 0, 4'hF);
        gpio_i_c = 1'b1; wait_clk(6);
        apb_read(R_DIN); check("C DATA_IN", rd, 1);
        apb_write(R_ITYPE, 1, 4'hF); apb_write(R_IBOTH, 1, 4'hF); apb_write(R_IEN, 1, 4'hF);
        gpio_i_c = 1'b0; wait_clk(6); check("C falling", irq_c, 1);
        apb_write(R_ISTAT, 1, 4'hF); wait_clk(4); check("C clear", irq_c, 0);
        gpio_i_c = 1'b1; wait_clk(6); check("C rising", irq_c, 1);
        apb_write(R_ISTAT, 1, 4'hF); wait_clk(4);
        apb_write(R_IEN, 0, 4'hF); apb_write(R_ITYPE, 0, 4'hF); apb_write(R_IBOTH, 0, 4'hF);
        gpio_i_c = 1'b0;

        //======================================================================
        begin_test(15, "standalone boot-mode: glitch, noise, async reset");
        noisy_en = 1'b0; bm1_pin = 2'b01; bm2_pin = 2'b00; bm3_pin = 2'b00;
        rb_n = 1'b0; wait_clk(3); #1 rb_n = 1'b1; wait_clk(40);
        check("bm1 ready",   bm1_ready, 1); check("bm1 mode", bm1_mode, 2'b01);
        check("bm1 no tmo",  bm1_tmo, 0);
        // pins glitching while sampling: lock only after they settle
        bm1_pin = 2'b11; rb_n = 1'b0; wait_clk(3); #1 rb_n = 1'b1;
        wait_clk(5);  #1 bm1_pin = 2'b00;
        wait_clk(5);  #1 bm1_pin = 2'b10;
        wait_clk(8);
        check("bm1 not ready while glitching", bm1_ready, 0);
        wait_clk(40);
        check("bm1 ready after settle", bm1_ready, 1);
        check("bm1 final value latched", bm1_mode, 2'b10);
        // noisy pins: timeout locks bm2, never-timeout bm3 stays unlocked
        noisy_en = 1'b1; bm2_pin = 2'b00; bm3_pin = 2'b00;
        rb_n = 1'b0; wait_clk(3); #1 rb_n = 1'b1;
        wait_clk(260);
        check("bm2 ready by timeout", n_ready, 1);
        check("bm2 timeout flag",     n_tmo,   1);
        check("bm2 mode is known",    (^bm2_mode === 1'bx), 0);
        wait_clk(1700);
        check("bm3 still waiting (no timeout)", bm3_ready, 0);
        check("bm3 no timeout flag",            bm3_tmo,   0);
        noisy_en = 1'b0;
        // asynchronous reset in the middle of a lock
        bm1_pin = 2'b01; rb_n = 1'b0; wait_clk(3); #1 rb_n = 1'b1; wait_clk(40);
        check("bm1 locked 01", bm1_mode, 2'b01);
        bm1_pin = 2'b10;
        @(posedge clk); #3 rb_n = 1'b0; #1;
        check("async reset: ready low", bm1_ready, 0);
        check("async reset: mode default", bm1_mode, 0);
        check("async reset: tmo low", bm1_tmo, 0);
        wait_clk(3); @(posedge clk); #1 rb_n = 1'b1; wait_clk(40);
        check("relock new value", bm1_mode, 2'b10);

        //======================================================================
        begin_test(16, "reset mid-operation, no false edge, relock");
        tgt = 0;
        apb_write(R_DOUT, 32'hFFFF, 4'hF); apb_write(R_DIR, 32'hFFFF, 4'hF);
        apb_write(R_PU, 32'hFFFF, 4'hF);   apb_write(R_PD, 32'hFFFF, 4'hF);
        apb_write(R_ITYPE, 32'hFFFF, 4'hF); apb_write(R_IPOL, 32'hFFFF, 4'hF);
        apb_write(R_IEN, 32'hFFFF, 4'hF);
        @(posedge clk); #1 gpio_i = 16'hFFFF; wait_clk(6);
        check("A irq pending before reset", irq, 1);
        tgt = 1;
        apb_write(R_DOUT, 32'h1234_5678, 4'hF); apb_write(R_DIR, 32'hFFFF_FFFF, 4'hF);
        apb_write(R_PU, 32'hFFFF_FFFF, 4'hF);   apb_write(R_PD, 32'h0, 4'hF);
        gpio_i_b = 32'hFFFF_FFFF; boot_pin = 2'b11; boot_pin_b = 8'h77; boot_pin_c = 1'b0;
        wait_clk(4);
        @(posedge clk); #3 rst_n = 1'b0; #1;                         // asynchronous assert
        check("reset: A oe",   gpio_oe,  0);   check("reset: A out", gpio_o, 0);
        check("reset: A pu",   gpio_pu,  0);   check("reset: A irq", irq, 0);
        check("reset: A boot", boot_ready, 0); check("reset: A mode", boot_mode, 0);
        check("reset: B out",  gpio_o_b,  32'h5A5A_A5A5);
        check("reset: B oe",   gpio_oe_b, 32'h0000_FFFF);
        check("reset: B pu",   gpio_pu_b, 32'h0000_0001);
        check("reset: B pd",   gpio_pd_b, 32'h8000_0000);
        check("reset: B mode", boot_mode_b, 8'hA5);
        check("reset: B irq",  irq_b, 0);
        wait_clk(3); @(posedge clk); #1 rst_n = 1'b1;
        // all pins are HIGH across the reset: enabling edge irqs must not fire
        tgt = 0;
        apb_write(R_ITYPE, 32'hFFFF, 4'hF); apb_write(R_IPOL, 32'hFFFF, 4'hF);
        apb_write(R_IEN, 32'hFFFF, 4'hF); wait_clk(10);
        check("A no false edge", irq, 0);
        apb_read(R_ISTAT); check("A STAT empty", rd, 0);
        tgt = 1;
        apb_write(R_ITYPE, 32'hFFFF_FFFF, 4'hF); apb_write(R_IPOL, 32'hFFFF_FFFF, 4'hF);
        apb_write(R_IEN, 32'hFFFF_FFFF, 4'hF); wait_clk(10);
        check("B no false edge (3-stage)", irq_b, 0);
        apb_read(R_ISTAT); check("B STAT empty", rd, 0);
        wait_clk(40);
        check("A relocked on new pins", boot_mode,   2'b11);
        check("B relocked on new pins", boot_mode_b, 8'h77);
        check("C relocked on new pin",  boot_mode_c, 1'b0);
        tgt = 0; apb_write(R_IEN, 0, 4'hF); apb_write(R_ITYPE, 0, 4'hF); apb_write(R_IPOL, 0, 4'hF);
        tgt = 1; apb_write(R_IEN, 0, 4'hF); apb_write(R_ITYPE, 0, 4'hF); apb_write(R_IPOL, 0, 4'hF);
        gpio_i = 16'h0; gpio_i_b = 32'h0; wait_clk(8);
        tgt = 0; apb_write(R_ISTAT, 32'hFFFF, 4'hF);
        tgt = 1; apb_write(R_ISTAT, 32'hFFFF_FFFF, 4'hF);

        //======================================================================
        begin_test(17, "random register stress with scoreboard (DUT A)");
        do_reset(2); wait_clk(2);
        tgt = 0;
        for (i = 0; i < 8; i = i + 1) m[i] = 32'h0;
        for (n = 0; n < 1500; n = n + 1) begin
            op = {$random(seed)} % 12;
            r  = $random(seed);
            st = (n % 4 == 0) ? 4'hF : $random(seed);
            if (op < 8) begin                               // write RW register op
                apb_write(raddr(op), r, st);
                m[op] = ((m[op] & ~smask(st)) | (r & smask(st))) & 32'h0000_FFFF;
                ri = op;
            end else if (op < 11) begin                     // SET / CLR / TOG on DATA_OUT
                case (op)
                    8:  begin apb_write(R_DSET, r, st); m[0] = (m[0] |  (r & smask(st))) & 32'hFFFF; end
                    9:  begin apb_write(R_DCLR, r, st); m[0] = (m[0] & ~(r & smask(st))) & 32'hFFFF; end
                    default: begin apb_write(R_DTOG, r, st); m[0] = (m[0] ^ (r & smask(st))) & 32'hFFFF; end
                endcase
                ri = 0;
            end else ri = {$random(seed)} % 8;
            apb_read(raddr(ri));
            check("scoreboard read", rd, m[ri]);
            if (n % 50 == 0) begin
                check("scoreboard pad out", gpio_o,  m[0]);
                check("scoreboard pad oe",  gpio_oe, m[1]);
                check("scoreboard pad pu",  gpio_pu, m[2]);
                check("scoreboard pad pd",  gpio_pd, m[3]);
            end
        end
        check("scoreboard final out", gpio_o,  m[0]);
        check("scoreboard final oe",  gpio_oe, m[1]);

        //======================================================================
        begin_test(18, "no false edge after reset, deep synchroniser");
        tgt = 3;
        for (k = 0; k <= 2; k = k + 1) begin
            gpio_i_d = 4'hF;                                         // HIGH across the reset
            do_reset(3);
            wait_clk(k);                                             // fastest software: k = 0
            apb_write(R_IPOL,  32'hF, 4'hF);                         // rising
            apb_write(R_ITYPE, 32'hF, 4'hF);                         // edge
            apb_write(R_IEN,   32'hF, 4'hF);
            wait_clk(20);
            check("D no false edge", irq_d, 0);
            apb_read(R_ISTAT); check("D STAT empty", rd, 0);
        end
        apb_read(R_CAP); check("D CAP", rd, 32'h4750_0104);
        @(posedge clk); #1 gpio_i_d[2] = 1'b0; wait_clk(14);
        check("D still quiet on a falling edge", irq_d, 0);
        @(posedge clk); #1 gpio_i_d[2] = 1'b1; wait_clk(14);
        check("D real rising edge works", irq_d, 1);
        apb_read(R_ISTAT); check("D STAT bit2", rd, 32'h4);
        apb_write(R_ISTAT, 32'hF, 4'hF); wait_clk(4);
        check("D cleared", irq_d, 0);

        //======================================================================
        $display("");
        $display("Checks run : %0d  (edge/clear coincidences seen: %0d)", chk_cnt, coinc_cnt);
        if (err_cnt == 0) $display("TB RESULT: PASS");
        else              $display("TB RESULT: FAIL (%0d errors)", err_cnt);
        $finish;
    end

    // watchdog
    initial begin
        #8_000_000;
        $display("TB RESULT: FAIL (timeout)");
        $finish;
    end

endmodule
