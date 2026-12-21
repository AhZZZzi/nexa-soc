//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_uart.v
//  Module      : tb_nexa_uart
//  Description : Self-checking regression for nexa_apb_uart (nexa_uart_baud,
//                nexa_uart_tx, nexa_uart_rx). Prints "TB RESULT: PASS" or
//                "TB RESULT: FAIL".
//  DUTs        : A  defaults: FIFO 16, DIV_W 16, RTS/CTS, majority sampling,
//                   reset baud 54 + 4/16, everything disabled after reset
//                B  FIFO 4, DIV_W 8, 3-stage sync, NO flow control, NO majority,
//                   TX+RX enabled out of reset
//                C  FIFO 256, DIV_W 12, RTS/CTS
//                All three share one APB master ("tgt" selects the target).
//                Serial side: a bit-banging sender (any format, bad parity,
//                bad stop, break, glitch, clock skew) and one frame decoder per
//                TXD pin that also checks parity and stop bits.
//  Tests       : 1  baud generator: period = 16*DIV + FRAC, tick_bit, DIV = 0
//                2  reset state, reset values, CAP register, idle pins
//                3  walking-1 / byte strobes on every RW register
//                4  read-only registers, PSLVERR, full address-space scan
//                5  APB: back-to-back transfers, pready, no X
//                6  TX exact bit time for several DIV / FRAC
//                7  TX format matrix: 4 widths x 5 parity x 2 stop (A and B)
//                8  TX FIFO: full, TX_OVF, flush, TX_EN, CTS, level, TX_DONE
//                9  RX format matrix (A and B)
//                10 RX errors: parity, framing, break, glitch, clock skew
//                11 RX FIFO: overrun, order, level irq, flush, timeout irq
//                12 RTS flow control, CTS ignored without HAS_FLOW
//                13 loopback and break generation
//                14 link A <-> B, random formats, random payload, scoreboard
//                15 link C -> A with RTS / CTS, slow reader, no overrun
//                16 deep FIFO (256): 9-bit level, overrun at 256
//                17 reset in the middle of operation, no false char
//                18 random register stress with a shadow model
//                19 noise rejection: 30 ns pulse at every bit position,
//                   majority DUT immune, single-sample DUT corrupted
//                20 DMA request hooks, VERSION, format captured at frame start
//                21 INT_STAT write-1-to-clear: untouched bits stay
//                Run with +quick to skip the slow tests (7, 9, 14, 15, 16).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_uart;

    //--------------------------------------------------------------------------
    // Clock / reset
    //--------------------------------------------------------------------------
    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;                       // 100 MHz

    //--------------------------------------------------------------------------
    // Shared APB master, target select
    //--------------------------------------------------------------------------
    reg         psel = 1'b0, penable = 1'b0, pwrite = 1'b0;
    reg  [11:0] paddr  = 12'd0;
    reg  [31:0] pwdata = 32'd0;
    reg  [3:0]  pstrb  = 4'hF;
    integer     tgt    = 0;                     // 0 = A, 1 = B, 2 = C

    wire psel_a = psel & (tgt == 0);
    wire psel_b = psel & (tgt == 1);
    wire psel_c = psel & (tgt == 2);

    wire [31:0] prdata_a, prdata_b, prdata_c;
    wire        pready_a, pready_b, pready_c;
    wire        pslverr_a, pslverr_b, pslverr_c;

    wire [31:0] prdata  = (tgt == 0) ? prdata_a  : (tgt == 1) ? prdata_b  : prdata_c;
    wire        pready  = (tgt == 0) ? pready_a  : (tgt == 1) ? pready_b  : pready_c;
    wire        pslverr = (tgt == 0) ? pslverr_a : (tgt == 1) ? pslverr_b : pslverr_c;

    //--------------------------------------------------------------------------
    // Pads
    //--------------------------------------------------------------------------
    reg  [2:0] rxd_drv = 3'b111;                // stimulus on RXD (idle = 1)
    reg  [2:0] cts_drv = 3'b000;                // stimulus on CTS_N (0 = clear)
    reg        link_ab = 1'b0;                  // A.txd -> B.rxd, B.txd -> A.rxd
    reg        link_ca = 1'b0;                  // C.txd -> A.rxd, A.rts_n -> C.cts_n

    wire txd_a, txd_b, txd_c;
    wire rts_n_a, rts_n_b, rts_n_c;
    wire irq_a, irq_b, irq_c;
    wire dma_rx_a, dma_tx_a, dma_rx_b, dma_tx_b, dma_rx_c, dma_tx_c;

    wire rxd_a   = link_ab ? txd_b : (link_ca ? txd_c : rxd_drv[0]);
    wire rxd_b   = link_ab ? txd_a : rxd_drv[1];
    wire rxd_c   = rxd_drv[2];
    wire cts_n_a = cts_drv[0];
    wire cts_n_b = cts_drv[1];
    wire cts_n_c = link_ca ? rts_n_a : cts_drv[2];

    wire [2:0] txd_v   = {txd_c, txd_b, txd_a};
    wire [2:0] rts_n_v = {rts_n_c, rts_n_b, rts_n_a};
    wire [2:0] irq_v   = {irq_c, irq_b, irq_a};

    //--------------------------------------------------------------------------
    // DUTs
    //--------------------------------------------------------------------------
    nexa_apb_uart dut_a (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_a), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_a), .pready(pready_a), .pslverr(pslverr_a),
        .rxd_i(rxd_a), .txd_o(txd_a), .cts_n_i(cts_n_a), .rts_n_o(rts_n_a),
        .irq_o(irq_a), .dma_rx_req_o(dma_rx_a), .dma_tx_req_o(dma_tx_a)
    );

    nexa_apb_uart #(
        .FIFO_ADDR_W(2), .DIV_W(8), .SYNC_STAGES(3), .RX_MAJORITY(0),
        .HAS_FLOW(0), .DIV_RESET(4), .FRAC_RESET(0), .CTRL_RESET(6'b000011)
    ) dut_b (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_b), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_b), .pready(pready_b), .pslverr(pslverr_b),
        .rxd_i(rxd_b), .txd_o(txd_b), .cts_n_i(cts_n_b), .rts_n_o(rts_n_b),
        .irq_o(irq_b), .dma_rx_req_o(dma_rx_b), .dma_tx_req_o(dma_tx_b)
    );

    nexa_apb_uart #(
        .FIFO_ADDR_W(8), .DIV_W(12), .DIV_RESET(4), .FRAC_RESET(0)
    ) dut_c (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_c), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_c), .pready(pready_c), .pslverr(pslverr_c),
        .rxd_i(rxd_c), .txd_o(txd_c), .cts_n_i(cts_n_c), .rts_n_o(rts_n_c),
        .irq_o(irq_c), .dma_rx_req_o(dma_rx_c), .dma_tx_req_o(dma_tx_c)
    );

    //--------------------------------------------------------------------------
    // Stand-alone baud generator (test 1)
    //--------------------------------------------------------------------------
    reg         bd_rst_n = 1'b0;
    reg         bd_en    = 1'b0;
    reg  [15:0] bd_div   = 16'd0;
    reg  [3:0]  bd_frac  = 4'd0;
    wire        bd_t16, bd_tbit;

    nexa_uart_baud #(.DIV_W(16)) u_bd (
        .clk(clk), .rst_n(bd_rst_n), .en_i(bd_en),
        .div_i(bd_div), .frac_i(bd_frac),
        .tick16_o(bd_t16), .tick_bit_o(bd_tbit)
    );

    integer cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;

    integer t16_n = 0, tb_n = 0;
    integer t16_cyc [0:127];
    integer tb_cyc  [0:15];
    reg     bd_rec = 1'b0;
    always @(posedge clk) begin
        if (bd_rec && bd_t16 && t16_n < 128) begin
            t16_cyc[t16_n] = cyc;
            t16_n = t16_n + 1;
        end
        if (bd_rec && bd_tbit && tb_n < 16) begin
            tb_cyc[tb_n] = cyc;
            tb_n = tb_n + 1;
        end
    end

    //--------------------------------------------------------------------------
    // Register offsets
    //--------------------------------------------------------------------------
    localparam [11:0] R_DATA = 12'h000, R_STATUS = 12'h004, R_CTRL = 12'h008,
                      R_FRAME = 12'h00C, R_BAUD  = 12'h010, R_IEN  = 12'h014,
                      R_ISTAT = 12'h018, R_IMASK = 12'h01C, R_FCTL = 12'h020,
                      R_FLVL  = 12'h024, R_CMD   = 12'h028, R_TMO  = 12'h02C,
                      R_CAP   = 12'h030, R_VER   = 12'h034;

    // CTRL bits
    localparam [31:0] C_TX = 32'h01, C_RX = 32'h02, C_LOOP = 32'h04,
                      C_CTS = 32'h08, C_RTS = 32'h10, C_BRK = 32'h20;

    //--------------------------------------------------------------------------
    // Bookkeeping
    //--------------------------------------------------------------------------
    integer    err_cnt = 0;
    integer    chk_cnt = 0;
    integer    test_id = 0;
    reg [31:0] rd;
    reg        err;
    reg        b2b = 1'b0;                      // back-to-back APB mode

    task chk;
        input [8*32-1:0] name;
        input [31:0]     got;
        input [31:0]     exp;
        begin
            chk_cnt = chk_cnt + 1;
            if (got !== exp) begin
                err_cnt = err_cnt + 1;
                $display("[%0t] FAIL %0s: got %h expected %h", $time, name, got, exp);
            end
        end
    endtask

    task fail;
        input [8*48-1:0] msg;
        begin
            err_cnt = err_cnt + 1;
            chk_cnt = chk_cnt + 1;
            $display("[%0t] FAIL %0s", $time, msg);
        end
    endtask

    task begin_test;
        input integer id;
        input [8*48-1:0] name;
        begin
            test_id = id;
            $display("---- TEST %0d : %0s", id, name);
        end
    endtask

    //--------------------------------------------------------------------------
    // APB master
    //--------------------------------------------------------------------------
    task apb_wr;
        input [11:0] a;
        input [31:0] d;
        input [3:0]  s;
        begin
            if (!b2b) @(posedge clk);
            #1;
            psel = 1'b1; penable = 1'b0; pwrite = 1'b1;
            paddr = a; pwdata = d; pstrb = s;
            @(posedge clk); #1;
            penable = 1'b1;
            err = pslverr;
            @(posedge clk); #1;
            if (!b2b) begin
                psel = 1'b0; penable = 1'b0; pwrite = 1'b0;
            end
        end
    endtask

    task apb_rd;
        input [11:0] a;
        begin
            if (!b2b) @(posedge clk);
            #1;
            psel = 1'b1; penable = 1'b0; pwrite = 1'b0;
            paddr = a; pstrb = 4'hF;
            @(posedge clk); #1;
            penable = 1'b1;
            rd  = prdata;
            err = pslverr;
            @(posedge clk); #1;
            if (!b2b) begin
                psel = 1'b0; penable = 1'b0;
            end
        end
    endtask

    task wr;                                    // full-word write
        input [11:0] a;
        input [31:0] d;
        begin apb_wr(a, d, 4'hF); end
    endtask

    task sel;
        input integer n;
        begin tgt = n; end
    endtask

    task rdchk;                                 // read, mask, compare
        input [8*32-1:0] name;
        input [11:0]     a;
        input [31:0]     mask;
        input [31:0]     exp;
        begin
            apb_rd(a);
            chk(name, rd & mask, exp);
        end
    endtask

    //--------------------------------------------------------------------------
    // Frame format helpers
    //--------------------------------------------------------------------------
    // par: 0 none, 1 even, 2 odd, 3 mark (1), 4 space (0)
    integer fmt_db  [0:2];                      // 0..3 = 5..8 bits
    integer fmt_par [0:2];
    integer fmt_st  [0:2];                      // 1 or 2 stop bits
    real    cur_bt  [0:2];                      // bit time in ns, per DUT
    integer cur_div [0:2];
    integer cur_frac[0:2];

    function [7:0] fmask;
        input integer db;
        begin
            case (db)
                0:       fmask = 8'h1F;
                1:       fmask = 8'h3F;
                2:       fmask = 8'h7F;
                default: fmask = 8'hFF;
            endcase
        end
    endfunction

    function [31:0] frame_word;
        input integer db;
        input integer par;
        input integer st;
        reg pen, podd, pst;
        begin
            pen  = (par != 0);
            podd = (par == 2) || (par == 3);
            pst  = (par == 3) || (par == 4);
            frame_word = {26'd0, pst, podd, pen, (st == 2), db[1:0]};
        end
    endfunction

    function parity_bit;
        input [7:0]  d;
        input integer db;
        input integer par;
        reg x;
        begin
            x = ^(d & fmask(db));
            case (par)
                1:       parity_bit = x;
                2:       parity_bit = ~x;
                3:       parity_bit = 1'b1;
                default: parity_bit = 1'b0;
            endcase
        end
    endfunction

    task set_fmt;
        input integer n;
        input integer db;
        input integer par;
        input integer st;
        begin
            fmt_db[n] = db; fmt_par[n] = par; fmt_st[n] = st;
            sel(n);
            wr(R_FRAME, frame_word(db, par, st));
        end
    endtask

    task set_baud;
        input integer n;
        input integer div;
        input integer frac;
        begin
            cur_div[n]  = div;
            cur_frac[n] = frac;
            cur_bt[n]   = (16.0 * div + frac) * 10.0;
            sel(n);
            wr(R_BAUD, (frac << 16) | div);
        end
    endtask

    //--------------------------------------------------------------------------
    // Serial sender (drives RXD)
    //--------------------------------------------------------------------------
    real bt_tx = 640.0;

    task ser_send;
        input integer n;
        input [7:0]   d;
        input integer db;
        input integer par;
        input integer st;
        input integer badpar;
        input integer badstop;
        integer i;
        reg     pb;
        begin
            rxd_drv[n] = 1'b0;  #(bt_tx);                       // start
            for (i = 0; i < 5 + db; i = i + 1) begin
                rxd_drv[n] = d[i];  #(bt_tx);
            end
            if (par != 0) begin
                pb = parity_bit(d, db, par);
                if (badpar != 0) pb = ~pb;
                rxd_drv[n] = pb;  #(bt_tx);
            end
            if (badstop != 0) begin
                rxd_drv[n] = 1'b0;  #(bt_tx);                  // stop = 0
                rxd_drv[n] = 1'b1;  #(bt_tx);                  // back to idle
            end else begin
                rxd_drv[n] = 1'b1;  #(bt_tx * st);
            end
        end
    endtask

    task ser_send_fmt;                                  // uses the current format
        input integer n;
        input [7:0]   d;
        begin
            ser_send(n, d, fmt_db[n], fmt_par[n], fmt_st[n], 0, 0);
        end
    endtask

    //--------------------------------------------------------------------------
    // Serial monitor (decodes TXD of one DUT, stores every frame)
    //--------------------------------------------------------------------------
    localparam MAXM = 1024;
    reg [7:0] mon_d  [0:3*MAXM-1];
    reg       mon_ok [0:3*MAXM-1];              // start, parity and stop correct
    integer   mon_cnt [0:2];

    task automatic mon_run;
        input integer n;
        reg [7:0] d;
        reg       s0, pbit, stop1, stop2, ok;
        integer   i;
        integer   db, par, st;
        begin
            forever begin
                wait (txd_v[n] === 1'b1);
                wait (txd_v[n] === 1'b0);
                db = fmt_db[n]; par = fmt_par[n]; st = fmt_st[n];
                #(cur_bt[n] / 2.0);
                s0 = txd_v[n];
                d  = 8'd0;
                for (i = 0; i < 5 + db; i = i + 1) begin
                    #(cur_bt[n]);
                    d[i] = txd_v[n];
                end
                ok = (s0 === 1'b0);
                if (par != 0) begin
                    #(cur_bt[n]);
                    pbit = txd_v[n];
                    if (pbit !== parity_bit(d, db, par)) ok = 1'b0;
                end
                #(cur_bt[n]);
                stop1 = txd_v[n];
                if (stop1 !== 1'b1) ok = 1'b0;
                if (st == 2) begin
                    #(cur_bt[n]);
                    stop2 = txd_v[n];
                    if (stop2 !== 1'b1) ok = 1'b0;
                end
                if (s0 === 1'b0) begin                        // not a glitch
                    if (mon_cnt[n] < MAXM) begin
                        mon_d [n*MAXM + mon_cnt[n]] = d;
                        mon_ok[n*MAXM + mon_cnt[n]] = ok;
                    end
                    mon_cnt[n] = mon_cnt[n] + 1;
                end
            end
        end
    endtask

    initial begin
        mon_cnt[0] = 0; mon_cnt[1] = 0; mon_cnt[2] = 0;
    end
    initial fork mon_run(0); mon_run(1); mon_run(2); join

    task mon_clr;
        input integer n;
        begin mon_cnt[n] = 0; end
    endtask

    task wait_mon;                                      // wait for cnt frames
        input integer n;
        input integer cnt;
        integer t;
        begin
            t = 0;
            while (mon_cnt[n] < cnt && t < 20000) begin
                #(cur_bt[n]);
                t = t + 1;
            end
            if (mon_cnt[n] < cnt) begin
                err_cnt = err_cnt + 1; chk_cnt = chk_cnt + 1;
                $display("[%0t] FAIL wait_mon: DUT %0d got %0d of %0d frames",
                         $time, n, mon_cnt[n], cnt);
            end
        end
    endtask

    task wait_bits;
        input integer n;
        input integer bits;
        begin #(cur_bt[n] * bits); end
    endtask

    //--------------------------------------------------------------------------
    // Polling helpers
    //--------------------------------------------------------------------------
    task wait_rx;                                       // until RX level >= cnt
        input integer n;
        input integer cnt;
        integer t;
        reg     done;
        begin
            sel(n);
            t = 0; done = 1'b0;
            while (!done && t < 4000) begin
                apb_rd(R_FLVL);
                if (rd[24:16] >= cnt) done = 1'b1;
                else begin #(cur_bt[n]/2.0); t = t + 1; end
            end
            if (!done) begin
                err_cnt = err_cnt + 1; chk_cnt = chk_cnt + 1;
                $display("[%0t] FAIL wait_rx: DUT %0d level %0d < %0d",
                         $time, n, rd[24:16], cnt);
            end
        end
    endtask

    task wait_tx_idle;                                  // FIFO empty and shifter idle
        input integer n;
        integer t;
        reg     done;
        begin
            sel(n);
            t = 0; done = 1'b0;
            while (!done && t < 4000) begin
                apb_rd(R_STATUS);
                if (rd[1] && !rd[2]) done = 1'b1;
                else begin #(cur_bt[n]/2.0); t = t + 1; end
            end
            if (!done) fail("wait_tx_idle timeout");
        end
    endtask

    //--------------------------------------------------------------------------
    // Reset and basic setup
    //--------------------------------------------------------------------------
    task do_reset;
        integer k;
        begin
            rst_n = 1'b0;
            repeat (6) @(posedge clk);
            chk("txd A high during reset", txd_a, 1'b1);
            chk("txd B high during reset", txd_b, 1'b1);
            chk("txd C high during reset", txd_c, 1'b1);
            #1 rst_n = 1'b1;
            repeat (4) @(posedge clk);
            for (k = 0; k < 3; k = k + 1) begin
                fmt_db[k] = 3; fmt_par[k] = 0; fmt_st[k] = 1;
                cur_div[k] = 4; cur_frac[k] = 0; cur_bt[k] = 640.0;
            end
            bt_tx = 640.0;
            rxd_drv = 3'b111;
            cts_drv = 3'b000;
            link_ab = 1'b0;
            link_ca = 1'b0;
            #(20 * 12 * 640.0);                    // let the monitors resync
            mon_clr(0); mon_clr(1); mon_clr(2);
        end
    endtask

    // fast baud, 8N1, given CTRL
    task cfg_basic;
        input integer n;
        input [31:0]  ctrl;
        begin
            set_baud(n, 4, 0);
            set_fmt(n, 3, 0, 1);
            sel(n);
            wr(R_CTRL, ctrl);
            mon_clr(n);
        end
    endtask

    //--------------------------------------------------------------------------
    // X monitors, pready, coincidence counters
    //--------------------------------------------------------------------------
    integer xerr_cnt = 0;
    always @(posedge clk) if (rst_n) begin
        if (^{txd_v, rts_n_v, irq_v, prdata, pready, pslverr} === 1'bx)
            xerr_cnt = xerr_cnt + 1;
        if (pready !== 1'b1) begin
            err_cnt = err_cnt + 1;
            $display("[%0t] FAIL pready is not 1", $time);
        end
    end

    reg saw_rts_high = 1'b0;
    always @(posedge clk) if (link_ca && rts_n_a) saw_rts_high <= 1'b1;

    // global watchdog
    initial begin
        #400_000_000;
        $display("TB RESULT: FAIL (watchdog)");
        $finish;
    end

    //--------------------------------------------------------------------------
    // TEST 1: baud generator
    //--------------------------------------------------------------------------
    task baud_case;
        input integer div;
        input integer frac;
        integer k, expc;
        begin
            bd_rec = 1'b0; bd_en = 1'b0; bd_div = div; bd_frac = frac;
            repeat (4) @(posedge clk);
            t16_n = 0; tb_n = 0;
            @(posedge clk); #1;
            bd_en = 1'b1; bd_rec = 1'b1;
            repeat (80 * (div + 1)) @(posedge clk);
            bd_rec = 1'b0; bd_en = 1'b0;
            expc = 16 * div + frac;
            if (t16_n < 64) fail("baud: too few ticks");
            else begin
                for (k = 0; k + 16 < t16_n; k = k + 7)
                    chk("baud 16-tick span", t16_cyc[k+16] - t16_cyc[k], expc);
                for (k = 1; k < tb_n; k = k + 1)
                    chk("baud tick_bit span", tb_cyc[k] - tb_cyc[k-1], expc);
                if (tb_n < 3) fail("baud: too few tick_bit");
            end
        end
    endtask

    task test_baud;
        begin
            begin_test(1, "baud generator");
            bd_rst_n = 1'b0; repeat (3) @(posedge clk); #1 bd_rst_n = 1'b1;
            baud_case(54, 4);
            baud_case(4, 0);
            baud_case(4, 8);
            baud_case(5, 13);
            baud_case(3, 15);
            baud_case(2, 1);
            baud_case(1, 0);
            baud_case(1, 15);
            // reset released with the generator already enabled (e.g. CTRL_RESET = TX_EN)
            bd_rec = 1'b0; bd_en = 1'b1; bd_div = 16'd4; bd_frac = 4'd0;
            bd_rst_n = 1'b0; repeat (3) @(posedge clk);
            t16_n = 0; tb_n = 0;
            #1 bd_rst_n = 1'b1; bd_rec = 1'b1;
            repeat (400) @(posedge clk);
            bd_rec = 1'b0; bd_en = 1'b0;
            chk("tick_bit is the 16th tick after reset", tb_cyc[0], t16_cyc[15]);
            // DIV = 0: no tick at all
            bd_rec = 1'b0; bd_en = 1'b0; bd_div = 16'd0; bd_frac = 4'd7;
            repeat (3) @(posedge clk);
            t16_n = 0; tb_n = 0; bd_en = 1'b1; bd_rec = 1'b1;
            repeat (400) @(posedge clk);
            chk("baud DIV=0 ticks", t16_n, 0);
            // en = 0: no tick
            bd_div = 16'd3; bd_en = 1'b0;
            repeat (400) @(posedge clk);
            chk("baud en=0 ticks", t16_n, 0);
            bd_rec = 1'b0;
        end
    endtask

    //--------------------------------------------------------------------------
    // TEST 2: reset state
    //--------------------------------------------------------------------------
    task test_reset_state;
        begin
            begin_test(2, "reset state, CAP, idle pins");
            do_reset;
            // DUT A
            sel(0);
            rdchk("A STATUS",  R_STATUS, 32'hFF, 32'hCA);
            rdchk("A CTRL",    R_CTRL,   32'hFFFF_FFFF, 32'h0);
            rdchk("A FRAME",   R_FRAME,  32'hFFFF_FFFF, 32'h3);
            rdchk("A BAUD",    R_BAUD,   32'hFFFF_FFFF, 32'h0004_0036);
            rdchk("A IEN",     R_IEN,    32'hFFFF_FFFF, 32'h0);
            rdchk("A ISTAT",   R_ISTAT,  32'hFFFF_FFFF, 32'h2);       // TX_THR level only
            rdchk("A IMASK",   R_IMASK,  32'hFFFF_FFFF, 32'h0);
            rdchk("A FCTL",    R_FCTL,   32'hFFFF_FFFF, 32'h0000_0001);
            rdchk("A FLVL",    R_FLVL,   32'hFFFF_FFFF, 32'h0);
            rdchk("A CMD",     R_CMD,    32'hFFFF_FFFF, 32'h0);
            rdchk("A TMO",     R_TMO,    32'hFFFF_FFFF, 32'h0);
            rdchk("A DATA",    R_DATA,   32'hFFFF_FFFF, 32'h0);
            rdchk("A CAP",     R_CAP,    32'hFFFF_FFFF, 32'h5541_0403);
            rdchk("A VERSION", R_VER,    32'hFFFF_FFFF, 32'h0101_0000);
            chk("A dma_rx idle", dma_rx_a, 1'b0);
            chk("A dma_tx idle", dma_tx_a, 1'b0);
            // DUT B
            sel(1);
            rdchk("B STATUS",  R_STATUS, 32'hFF, 32'h4A);
            rdchk("B CTRL",    R_CTRL,   32'hFFFF_FFFF, 32'h3);
            rdchk("B BAUD",    R_BAUD,   32'hFFFF_FFFF, 32'h0000_0004);
            rdchk("B CAP",     R_CAP,    32'hFFFF_FFFF, 32'h5541_0200);
            // DUT C
            sel(2);
            rdchk("C STATUS",  R_STATUS, 32'hFF, 32'hCA);
            rdchk("C BAUD",    R_BAUD,   32'hFFFF_FFFF, 32'h0000_0004);
            rdchk("C CAP",     R_CAP,    32'hFFFF_FFFF, 32'h5541_0803);
            // pins
            chk("txd A idle",  txd_a, 1'b1);
            chk("txd B idle",  txd_b, 1'b1);
            chk("txd C idle",  txd_c, 1'b1);
            chk("rts A",       rts_n_a, 1'b0);
            chk("rts B",       rts_n_b, 1'b0);
            chk("irq A",       irq_a, 1'b0);
            chk("irq B",       irq_b, 1'b0);
            chk("irq C",       irq_c, 1'b0);
            chk("mon A empty", mon_cnt[0], 0);
            chk("mon B empty", mon_cnt[1], 0);
        end
    endtask

    //--------------------------------------------------------------------------
    // TEST 3: register write / read, strobes
    //--------------------------------------------------------------------------
    integer w;
    task rw_walk;
        input integer     n;
        input [11:0]      a;
        input integer     bits;
        input [31:0]      resetval;
        input [31:0]      extra;                 // writable bits above "bits"
        reg [31:0]        m;
        begin
            sel(n);
            m = ((bits == 32) ? 32'hFFFF_FFFF : ((32'd1 << bits) - 1)) | extra;
            for (w = 0; w < bits; w = w + 1) begin
                wr(a, 32'd1 << w);
                apb_rd(a);
                chk("walk-1", rd, 32'd1 << w);
                chk("walk-1 err", err, 1'b0);
            end
            wr(a, 32'hFFFF_FFFF);
            apb_rd(a);
            chk("all ones masked", rd, m);
            wr(a, 32'h0);
            apb_rd(a);
            chk("all zeros", rd, 32'h0);
            wr(a, resetval);
        end
    endtask

    task test_registers;
        begin
            begin_test(3, "register walking-1 and byte strobes");
            do_reset;
            rw_walk(0, R_CTRL,  6,  32'h0, 32'h0);
            rw_walk(0, R_FRAME, 6,  32'h3, 32'h0);
            rw_walk(0, R_BAUD,  20, 32'h0004_0036, 32'h0);
            rw_walk(0, R_IEN,   9,  32'h0, 32'h0);
            rw_walk(0, R_FCTL,  16, 32'h1, 32'h0);
            rw_walk(0, R_TMO,   16, 32'h0, 32'h0);
            rw_walk(1, R_BAUD,  8,  32'h4, 32'h000F_0000);          // DIV_W 8: DIV bits only
            rw_walk(2, R_BAUD,  12, 32'h4, 32'h000F_0000);          // DIV_W 12

            // reduced DIV widths
            sel(1); wr(R_BAUD, 32'hFFFF_FFFF); apb_rd(R_BAUD);
            chk("B BAUD DIV_W=8", rd, 32'h000F_00FF);
            wr(R_BAUD, 32'h4);
            sel(2); wr(R_BAUD, 32'hFFFF_FFFF); apb_rd(R_BAUD);
            chk("C BAUD DIV_W=12", rd, 32'h000F_0FFF);
            wr(R_BAUD, 32'h4);

            // byte strobes
            sel(0);
            wr(R_BAUD, 32'h0);
            apb_wr(R_BAUD, 32'h0005_0007, 4'b0100);            // byte 2 only
            apb_rd(R_BAUD);  chk("strobe byte2", rd, 32'h0005_0000);
            apb_wr(R_BAUD, 32'h0000_AB00, 4'b0010);            // byte 1 only
            apb_rd(R_BAUD);  chk("strobe byte1", rd, 32'h0005_AB00);
            apb_wr(R_BAUD, 32'h1234_5678, 4'b0000);            // nothing
            apb_rd(R_BAUD);  chk("strobe none", rd, 32'h0005_AB00);
            apb_wr(R_BAUD, 32'h0000_00CD, 4'b0001);
            apb_rd(R_BAUD);  chk("strobe byte0", rd, 32'h0005_ABCD);
            wr(R_BAUD, 32'h0004_0036);
            apb_wr(R_FCTL, 32'hAA55_0000, 4'b0011);            // bytes 0,1: 0x0000
            apb_rd(R_FCTL);  chk("FCTL strobe", rd, 32'h0);
            apb_wr(R_FCTL, 32'h0000_1203, 4'b0011);
            apb_rd(R_FCTL);  chk("FCTL strobe 2", rd, 32'h0000_1203);
            wr(R_FCTL, 32'h1);

            // writing DATA without byte lane 0 does not push
            sel(0);
            apb_wr(R_DATA, 32'h0000_5500, 4'b0010);
            apb_rd(R_STATUS); chk("DATA lane1 no push", rd[1], 1'b1);

            // address bits [1:0] are ignored
            apb_wr(R_CTRL + 12'd3, 32'h0000_0010, 4'hF);
            apb_rd(R_CTRL + 12'd1); chk("addr[1:0] ignored", rd, 32'h10);
            wr(R_CTRL, 32'h0);
        end
    endtask

    //--------------------------------------------------------------------------
    // TEST 4: read-only registers, error response, address scan
    //--------------------------------------------------------------------------
    integer ai;
    task test_ro_scan;
        begin
            begin_test(4, "read-only registers, PSLVERR, address scan");
            do_reset;
            sel(0);
            wr(R_STATUS, 32'hFFFF_FFFF);  chk("STATUS write err", err, 1'b1);
            wr(R_IMASK,  32'hFFFF_FFFF);  chk("IMASK write err",  err, 1'b1);
            wr(R_FLVL,   32'hFFFF_FFFF);  chk("FLVL write err",   err, 1'b1);
            wr(R_CAP,    32'hFFFF_FFFF);  chk("CAP write err",    err, 1'b1);
            wr(R_VER,    32'hFFFF_FFFF);  chk("VERSION write err", err, 1'b1);
            rdchk("VERSION unchanged", R_VER, 32'hFFFF_FFFF, 32'h0101_0000);
            rdchk("CAP unchanged", R_CAP, 32'hFFFF_FFFF, 32'h5541_0403);
            wr(R_CMD,    32'h0);          chk("CMD write ok",     err, 1'b0);
            wr(R_DATA,   32'h0);          chk("DATA write ok",    err, 1'b0);
            wr(R_CTRL,   32'h0);          chk("CTRL write ok",    err, 1'b0);
            apb_rd(R_STATUS);             chk("STATUS read ok",   err, 1'b0);
            apb_rd(R_DATA);               chk("DATA read ok",     err, 1'b0);
            apb_rd(R_CMD);                chk("CMD read ok",      err, 1'b0);
            chk("CMD read 0", rd, 32'h0);
            // full 4 KB scan, every DUT
            for (ai = 0; ai < 3; ai = ai + 1) begin
                sel(ai);
                for (w = 14; w < 1024; w = w + 1) begin
                    apb_rd(w * 4);
                    if (err !== 1'b1 || rd !== 32'd0) begin
                        err_cnt = err_cnt + 1;
                        $display("[%0t] FAIL scan read 0x%03h DUT %0d: err=%b rd=%h",
                                 $time, w*4, ai, err, rd);
                    end
                    chk_cnt = chk_cnt + 1;
                end
                for (w = 14; w < 1024; w = w + 61) begin
                    wr(w * 4, 32'hFFFF_FFFF);
                    if (err !== 1'b1) begin
                        err_cnt = err_cnt + 1;
                        $display("[%0t] FAIL scan write 0x%03h DUT %0d", $time, w*4, ai);
                    end
                    chk_cnt = chk_cnt + 1;
                end
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // TEST 5: APB protocol
    //--------------------------------------------------------------------------
    task test_apb;
        begin
            begin_test(5, "APB: back-to-back, pready, no X");
            do_reset;
            sel(0);
            // back-to-back writes
            @(posedge clk);
            b2b = 1'b1;
            apb_wr(R_FRAME, 32'h0000_000A, 4'hF);
            apb_wr(R_FCTL,  32'h0000_0403, 4'hF);
            apb_wr(R_TMO,   32'h0000_1234, 4'hF);
            apb_wr(R_IEN,   32'h0000_0000, 4'hF);
            apb_rd(R_FRAME);  chk("b2b rd FRAME", rd, 32'h0A);
            apb_rd(R_FCTL);   chk("b2b rd FCTL",  rd, 32'h0403);
            apb_rd(R_TMO);    chk("b2b rd TMO",   rd, 32'h1234);
            apb_rd(R_CAP);    chk("b2b rd CAP",   rd, 32'h5541_0403);
            apb_rd(R_CAP);    chk("b2b rd CAP 2", rd, 32'h5541_0403);
            psel = 1'b0; penable = 1'b0; pwrite = 1'b0;
            b2b = 1'b0;
            wr(R_FRAME, 32'h3); wr(R_FCTL, 32'h1); wr(R_TMO, 32'h0);

            // ghost access: PENABLE without PSEL must do nothing
            @(posedge clk); #1 penable = 1'b1; pwrite = 1'b1; paddr = R_CTRL;
            pwdata = 32'h3F;
            @(posedge clk); #1 penable = 1'b0; pwrite = 1'b0;
            apb_rd(R_CTRL); chk("ghost write ignored", rd, 32'h0);

            // read of DATA with an empty FIFO has no side effect
            apb_rd(R_DATA); apb_rd(R_DATA);
            rdchk("empty read", R_FLVL, 32'hFFFF_FFFF, 32'h0);
            chk("no X so far", xerr_cnt, 0);
        end
    endtask

    //--------------------------------------------------------------------------
    // TEST 6: TX exact bit timing
    //--------------------------------------------------------------------------
    real    edge_t [0:15];
    integer edge_n;
    reg     edge_rec = 1'b0;
    always @(txd_a) if (edge_rec && edge_n < 16) begin
        edge_t[edge_n] = $realtime;
        edge_n = edge_n + 1;
    end

    task tx_time_case;
        input integer div;
        input integer frac;
        integer k;
        real    bt, dt;
        begin
            set_baud(0, div, frac);
            mon_clr(0);
            bt = (16.0 * div + frac) * 10.0;
            sel(0);
            wr(R_CTRL, C_TX);
            edge_n = 0; edge_rec = 1'b1;
            wr(R_DATA, 32'h55);
            wait_mon(0, 1);
            #(bt);
            edge_rec = 1'b0;
            chk("tx time: edges", edge_n, 10);
            for (k = 1; k < edge_n; k = k + 1) begin
                dt = edge_t[k] - edge_t[k-1];
                if (dt < bt - 0.5 || dt > bt + 0.5) begin
                    err_cnt = err_cnt + 1;
                    $display("[%0t] FAIL tx bit %0d: %f ns, expected %f (DIV=%0d FRAC=%0d)",
                             $time, k, dt, bt, div, frac);
                end
                chk_cnt = chk_cnt + 1;
            end
            chk("tx 0x55 data", mon_d[0], 8'h55);
            chk("tx 0x55 ok",   mon_ok[0], 1'b1);
            wr(R_CTRL, 32'h0);
            #(bt * 3);
        end
    endtask

    task test_tx_timing;
        begin
            begin_test(6, "TX exact bit time, fractional baud");
            do_reset;
            tx_time_case(4, 0);
            tx_time_case(4, 4);
            tx_time_case(4, 8);
            tx_time_case(5, 13);
            tx_time_case(3, 15);
            tx_time_case(2, 1);
            tx_time_case(1, 0);
            tx_time_case(7, 9);
            // DIV = 0: nothing is sent
            set_baud(0, 0, 0);
            sel(0);
            wr(R_CTRL, C_TX);
            wr(R_DATA, 32'hA5);
            mon_clr(0);
            #(30 * 640.0);
            chk("DIV=0 no frame", mon_cnt[0], 0);
            apb_rd(R_STATUS);
            chk("DIV=0 char waits", rd[1], 1'b0);
            set_baud(0, 4, 0);
            wait_mon(0, 1);
            chk("DIV=0 then 4 data", mon_d[0], 8'hA5);
            chk("DIV=0 then 4 ok",   mon_ok[0], 1'b1);
        end
    endtask

    //--------------------------------------------------------------------------
    // TEST 7: TX format matrix
    //--------------------------------------------------------------------------
    reg quick = 1'b0;
    integer seed = 32'h1BADC0DE;
    integer db_i, par_i, st_i, ci, nn;
    reg [7:0] txc [0:7];

    task test_tx_formats;
        begin
            begin_test(7, "TX format matrix (A and B)");
            do_reset;
            for (nn = 0; nn < 2; nn = nn + 1) begin
                cfg_basic(nn, C_TX | C_RX);
                for (db_i = 0; db_i < 4; db_i = db_i + 1)
                for (par_i = 0; par_i < 5; par_i = par_i + 1)
                for (st_i = 1; st_i <= 2; st_i = st_i + 1) begin
                    set_fmt(nn, db_i, par_i, st_i);
                    mon_clr(nn);
                    sel(nn);
                    for (ci = 0; ci < 3; ci = ci + 1) begin
                        txc[ci] = $random(seed);
                        if (ci == 0) txc[ci] = 8'hFF;
                        wr(R_DATA, {24'd0, txc[ci]});
                    end
                    wait_mon(nn, 3);
                    wait_bits(nn, 3);
                    chk("tx fmt count", mon_cnt[nn], 3);
                    for (ci = 0; ci < 3; ci = ci + 1) begin
                        if (mon_d[nn*MAXM+ci] !== (txc[ci] & fmask(db_i)) ||
                            mon_ok[nn*MAXM+ci] !== 1'b1) begin
                            err_cnt = err_cnt + 1;
                            $display("[%0t] FAIL tx DUT %0d db=%0d par=%0d st=%0d: got %h ok=%b exp %h",
                                     $time, nn, db_i, par_i, st_i,
                                     mon_d[nn*MAXM+ci], mon_ok[nn*MAXM+ci],
                                     txc[ci] & fmask(db_i));
                        end
                        chk_cnt = chk_cnt + 1;
                    end
                end
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // TEST 8: TX FIFO behaviour, flush, enable, CTS, interrupts
    //--------------------------------------------------------------------------
    integer ti;
    task test_tx_fifo;
        begin
            begin_test(8, "TX FIFO, flush, TX_EN, CTS, interrupts");
            do_reset;
            cfg_basic(0, C_CTS);                  // CTS_EN set, TX_EN clear
            sel(0);

            // TX disabled: characters stay in the FIFO
            for (ti = 0; ti < 5; ti = ti + 1) wr(R_DATA, 32'h30 + ti);
            apb_rd(R_FLVL);   chk("tx lvl 5", rd[8:0], 5);
            apb_rd(R_STATUS); chk("tx not empty", rd[1], 1'b0);
            #(40 * 640.0);
            chk("TX_EN=0 no frame", mon_cnt[0], 0);

            // enable but CTS high: still nothing
            cts_drv[0] = 1'b1;
            wr(R_CTRL, C_CTS | C_TX);
            #(40 * 640.0);
            chk("CTS=1 no frame", mon_cnt[0], 0);
            apb_rd(R_STATUS); chk("CTS status low", rd[6], 1'b0);

            // flush while blocked
            wr(R_CMD, 32'h1);
            #(200);
            apb_rd(R_FLVL);   chk("flush lvl", rd[8:0], 0);
            apb_rd(R_STATUS); chk("flush empty", rd[1], 1'b1);

            // fill to 16, 17th write is dropped with TX_OVF
            for (ti = 0; ti < 16; ti = ti + 1) wr(R_DATA, 32'h40 + ti);
            apb_rd(R_STATUS); chk("tx full", rd[0], 1'b1);
            apb_rd(R_FLVL);   chk("tx lvl 16", rd[8:0], 16);
            apb_rd(R_ISTAT);  chk("no TX_OVF yet", rd[8], 1'b0);
            wr(R_DATA, 32'hEE);
            apb_rd(R_ISTAT);  chk("TX_OVF set", rd[8], 1'b1);
            apb_rd(R_FLVL);   chk("still 16", rd[8:0], 16);
            wr(R_ISTAT, 32'h100);
            apb_rd(R_ISTAT);  chk("TX_OVF cleared", rd[8], 1'b0);

            // interrupts: TX_THR (level, trigger 4)
            wr(R_FCTL, 32'h0000_0401);            // TX_TRIG = 4
            wr(R_IEN,  32'h0000_0002);
            #(100);
            chk("irq low while 16 queued", irq_a, 1'b0);

            // release CTS: all 16 go out in order, 8N1
            cts_drv[0] = 1'b0;
            wait_mon(0, 16);
            wait_bits(0, 3);
            chk("sent 16", mon_cnt[0], 16);
            for (ti = 0; ti < 16; ti = ti + 1) begin
                if (mon_d[ti] !== 8'h40 + ti || mon_ok[ti] !== 1'b1) begin
                    err_cnt = err_cnt + 1;
                    $display("[%0t] FAIL tx fifo order %0d: %h", $time, ti, mon_d[ti]);
                end
                chk_cnt = chk_cnt + 1;
            end
            chk("irq TX_THR high when empty", irq_a, 1'b1);
            apb_rd(R_ISTAT);  chk("TX_DONE sticky", rd[7:0] & 8'h82, 8'h82);
            apb_rd(R_STATUS); chk("tx empty again", rd[2:1], 2'b01);
            wr(R_ISTAT, 32'hFFFF_FFFF);
            apb_rd(R_ISTAT);  chk("level bit not clearable", rd, 32'h2);
            wr(R_IEN, 32'h0);
            #(100);
            chk("irq low (IEN=0)", irq_a, 1'b0);

            // TX_DONE interrupt on its own
            wr(R_IEN, 32'h80);
            mon_clr(0);
            wr(R_DATA, 32'h99);
            #(100);
            chk("TX_DONE not yet", irq_a, 1'b0);
            wait_mon(0, 1);
            #(600);                                   // monitor stops at the stop-bit centre
            chk("irq TX_DONE", irq_a, 1'b1);
            apb_rd(R_IMASK);  chk("IMASK TX_DONE", rd, 32'h80);
            wr(R_ISTAT, 32'h80);
            #(100);
            chk("irq cleared by W1C", irq_a, 1'b0);

            // clearing TX_EN in the middle of a frame: frame finishes, next waits
            mon_clr(0);
            wr(R_IEN, 32'h0);
            wr(R_DATA, 32'h11); wr(R_DATA, 32'h22);
            #(3 * 640.0);                         // inside the first frame
            wr(R_CTRL, C_CTS);
            wait_mon(0, 1);
            #(30 * 640.0);
            chk("one frame only", mon_cnt[0], 1);
            chk("frame complete", mon_d[0], 8'h11);
            chk("frame ok",       mon_ok[0], 1'b1);
            apb_rd(R_FLVL);       chk("one char left", rd[8:0], 1);
            wr(R_CTRL, C_CTS | C_TX);
            wait_mon(0, 2);
            chk("second frame", mon_d[1], 8'h22);
        end
    endtask

    //--------------------------------------------------------------------------
    // TEST 9: RX format matrix
    //--------------------------------------------------------------------------
    task test_rx_formats;
        begin
            begin_test(9, "RX format matrix (A and B)");
            do_reset;
            for (nn = 0; nn < 2; nn = nn + 1) begin
                cfg_basic(nn, C_RX);
                for (db_i = 0; db_i < 4; db_i = db_i + 1)
                for (par_i = 0; par_i < 5; par_i = par_i + 1)
                for (st_i = 1; st_i <= 2; st_i = st_i + 1) begin
                    set_fmt(nn, db_i, par_i, st_i);
                    sel(nn);
                    wr(R_CMD, 32'h2);
                    for (ci = 0; ci < 3; ci = ci + 1) begin
                        txc[ci] = $random(seed);
                        if (ci == 0) txc[ci] = 8'hFF;
                        if (ci == 1) txc[ci] = 8'h00;
                        ser_send_fmt(nn, txc[ci]);
                    end
                    wait_rx(nn, 3);
                    for (ci = 0; ci < 3; ci = ci + 1) begin
                        apb_rd(R_DATA);
                        if (rd !== {24'd0, (txc[ci] & fmask(db_i))}) begin
                            err_cnt = err_cnt + 1;
                            $display("[%0t] FAIL rx DUT %0d db=%0d par=%0d st=%0d: got %h exp %h",
                                     $time, nn, db_i, par_i, st_i, rd,
                                     txc[ci] & fmask(db_i));
                        end
                        chk_cnt = chk_cnt + 1;
                    end
                    apb_rd(R_STATUS); chk("rx empty after", rd[3], 1'b1);
                end
                apb_rd(R_ISTAT);
                chk("no rx errors", rd & 32'h178, 32'h0);
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // TEST 10: RX errors, break, glitch, clock skew
    //--------------------------------------------------------------------------
    task test_rx_errors;
        begin
            begin_test(10, "RX parity / framing / break / glitch / skew");
            do_reset;
            for (nn = 0; nn < 2; nn = nn + 1) begin
                cfg_basic(nn, C_RX);
                set_fmt(nn, 3, 1, 1);                 // 8E1
                sel(nn);
                wr(R_IEN, 32'h0000_0078);             // FE, PE, BRK, OVR
                // bad parity
                ser_send(nn, 8'hA7, 3, 1, 1, 1, 0);
                wait_rx(nn, 1);
                apb_rd(R_DATA);   chk("PE: data+flag", rd, 32'h0000_01A7);
                apb_rd(R_ISTAT);  chk("PE sticky", rd & 32'h178, 32'h020);
                #(100); chk("PE irq", irq_v[nn], 1'b1);
                wr(R_ISTAT, 32'h020);
                #(100); chk("PE irq cleared", irq_v[nn], 1'b0);
                // bad stop
                ser_send(nn, 8'h5A, 3, 1, 1, 0, 1);
                wait_rx(nn, 1);
                apb_rd(R_DATA);   chk("FE: data+flag", rd, 32'h0000_025A);
                apb_rd(R_ISTAT);  chk("FE sticky", rd & 32'h178, 32'h010);
                wr(R_ISTAT, 32'h010);
                // good frame after the errors
                ser_send(nn, 8'h3C, 3, 1, 1, 0, 0);
                wait_rx(nn, 1);
                apb_rd(R_DATA);   chk("good after errors", rd, 32'h0000_003C);
                // break: 25 bit times low, exactly one character
                rxd_drv[nn] = 1'b0;
                #(25 * 640.0);
                rxd_drv[nn] = 1'b1;
                #(3 * 640.0);
                apb_rd(R_FLVL);   chk("break: one char", rd[24:16], 1);
                apb_rd(R_DATA);   chk("break: data", rd, 32'h0000_0600);
                apb_rd(R_ISTAT);  chk("break sticky", rd & 32'h178, 32'h050);
                wr(R_ISTAT, 32'h178);
                // frame right after the break
                ser_send(nn, 8'hC3, 3, 1, 1, 0, 0);
                wait_rx(nn, 1);
                apb_rd(R_DATA);   chk("good after break", rd, 32'h0000_00C3);
                // glitch shorter than half a bit: ignored
                rxd_drv[nn] = 1'b0;  #(0.25 * 640.0);  rxd_drv[nn] = 1'b1;
                #(30 * 640.0);
                apb_rd(R_FLVL);   chk("glitch ignored", rd[24:16], 0);
                ser_send(nn, 8'h81, 3, 1, 1, 0, 0);
                wait_rx(nn, 1);
                apb_rd(R_DATA);   chk("good after glitch", rd, 32'h0000_0081);
                // clock skew +-3 % (4 characters at a time: DUT B has 4 entries)
                for (w = 0; w < 2; w = w + 1) begin
                    bt_tx = (w == 0) ? 640.0 * 1.03 : 640.0 * 0.97;
                    for (ci = 0; ci < 4; ci = ci + 1) ser_send(nn, 8'h6B + 8'h26 * w + ci, 3, 1, 1, 0, 0);
                    bt_tx = 640.0;
                    wait_rx(nn, 4);
                    for (ci = 0; ci < 4; ci = ci + 1) begin
                        apb_rd(R_DATA);
                        chk("skew data+flags", rd, {24'd0, 8'h6B + 8'h26 * w + ci});
                    end
                end
                wr(R_ISTAT, 32'h178);
                wr(R_CMD, 32'h2);
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // TEST 11: RX FIFO, overrun, level interrupt, flush, timeout
    //--------------------------------------------------------------------------
    task test_rx_fifo;
        begin
            begin_test(11, "RX FIFO overrun, level irq, flush, timeout");
            do_reset;
            cfg_basic(0, C_RX);
            sel(0);
            wr(R_FCTL, 32'h0000_0004);             // RX_TRIG = 4
            wr(R_IEN,  32'h0000_0009);             // RX_THR, OVR
            for (ci = 0; ci < 3; ci = ci + 1) ser_send_fmt(0, 8'h20 + ci);
            wait_rx(0, 3);
            #(100); chk("irq low below trigger", irq_a, 1'b0);
            ser_send_fmt(0, 8'h23);
            wait_rx(0, 4);
            #(100); chk("irq RX_THR at trigger", irq_a, 1'b1);
            apb_rd(R_ISTAT);  chk("RX_THR level", rd & 32'h1, 32'h1);
            wr(R_ISTAT, 32'h1);
            apb_rd(R_ISTAT);  chk("RX_THR not clearable", rd & 32'h1, 32'h1);
            apb_rd(R_DATA);   chk("rd first", rd, 32'h20);
            #(100); chk("irq falls below trigger", irq_a, 1'b0);

            // overrun: 18 more characters (3 + 15 = 18 after the pop, FIFO holds 16)
            for (ci = 4; ci < 19; ci = ci + 1) ser_send_fmt(0, 8'h20 + ci);
            ser_send_fmt(0, 8'h77);
            ser_send_fmt(0, 8'h78);
            #(2 * 640.0);
            apb_rd(R_FLVL);   chk("rx lvl 16", rd[24:16], 16);
            apb_rd(R_STATUS); chk("rx full", rd[4:3], 2'b10);
            apb_rd(R_ISTAT);  chk("OVR sticky", rd & 32'h8, 32'h8);
            chk("irq OVR", irq_a, 1'b1);
            for (ci = 1; ci < 17; ci = ci + 1) begin
                apb_rd(R_DATA);
                chk("order after overrun", rd, 32'h20 + ci);
            end
            apb_rd(R_STATUS); chk("rx empty", rd[3], 1'b1);
            wr(R_ISTAT, 32'h8);
            #(100); chk("irq OVR cleared", irq_a, 1'b0);
            wr(R_IEN, 32'h0);

            // flush
            for (ci = 0; ci < 6; ci = ci + 1) ser_send_fmt(0, 8'hB0 + ci);
            wait_rx(0, 6);
            wr(R_CMD, 32'h2);
            #(200);
            apb_rd(R_FLVL);   chk("rx flush", rd[24:16], 0);
            apb_rd(R_STATUS); chk("rx flush empty", rd[3], 1'b1);

            // receive timeout: 20 bit times
            wr(R_TMO, 32'd20);
            wr(R_IEN, 32'h4);
            wr(R_FCTL, 32'h0000_0010);             // RX_THR far away
            ser_send_fmt(0, 8'hD4);
            wait_rx(0, 1);
            #(12 * 640.0);
            apb_rd(R_ISTAT);  chk("TMO not yet", rd & 32'h4, 32'h0);
            #(14 * 640.0);
            apb_rd(R_ISTAT);  chk("TMO fired", rd & 32'h4, 32'h4);
            chk("irq RX_TMO", irq_a, 1'b1);
            wr(R_ISTAT, 32'h4);
            #(60 * 640.0);
            apb_rd(R_ISTAT);  chk("TMO no refire", rd & 32'h4, 32'h0);
            apb_rd(R_DATA);   chk("TMO char", rd, 32'hD4);
            // reading restarts the logic: new char, new timeout
            ser_send_fmt(0, 8'hD5);
            wait_rx(0, 1);
            #(26 * 640.0);
            apb_rd(R_ISTAT);  chk("TMO fires again", rd & 32'h4, 32'h4);
            wr(R_ISTAT, 32'h4);
            // activity before the timeout keeps it quiet
            ser_send_fmt(0, 8'hD6);
            #(5 * 640.0);
            ser_send_fmt(0, 8'hD7);
            #(5 * 640.0);
            ser_send_fmt(0, 8'hD8);
            apb_rd(R_ISTAT);  chk("TMO held off", rd & 32'h4, 32'h0);
            #(25 * 640.0);
            apb_rd(R_ISTAT);  chk("TMO fires after the last char", rd & 32'h4, 32'h4);
            wr(R_ISTAT, 32'h4);
            // exact timeout: 5 bit times, at five different alignments to the bit tick
            wr(R_TMO, 32'd5);
            for (ti = 0; ti < 5; ti = ti + 1) begin
                wr(R_ISTAT, 32'h4);
                wr(R_CMD, 32'h2);
                #(ti * 640.0 / 5.0);
                ser_send_fmt(0, 8'h42);
                wait_rx(0, 1);                              // about half a bit after the push
                #(3.4 * 640.0);                             // push + 3.9 bit times
                apb_rd(R_ISTAT);  chk("TMO not before N-1 bits", rd & 32'h4, 32'h0);
                #(1.2 * 640.0);                             // push + 5.1 bit times
                apb_rd(R_ISTAT);  chk("TMO by N bits", rd & 32'h4, 32'h4);
            end
            wr(R_ISTAT, 32'h4);
            // a read restarts the timeout: two characters, one read close to the limit
            wr(R_TMO, 32'd20);
            wr(R_ISTAT, 32'h4);
            wr(R_CMD, 32'h2);
            ser_send_fmt(0, 8'hE1);
            ser_send_fmt(0, 8'hE2);
            wait_rx(0, 2);
            #(14 * 640.0);
            apb_rd(R_DATA);                                 // pop E1, the timer starts again
            #(10 * 640.0);
            apb_rd(R_ISTAT);  chk("read restarts timeout (not yet)", rd & 32'h4, 32'h0);
            #(12 * 640.0);
            apb_rd(R_ISTAT);  chk("read restarts timeout (then fires)", rd & 32'h4, 32'h4);
            wr(R_ISTAT, 32'h4);
            // RX empty: no timeout
            wr(R_CMD, 32'h2);
            #(60 * 640.0);
            apb_rd(R_ISTAT);  chk("TMO none when empty", rd & 32'h4, 32'h0);
            wr(R_IEN, 32'h0);
            wr(R_TMO, 32'h0);
        end
    endtask

    //--------------------------------------------------------------------------
    // TEST 12: RTS / CTS
    //--------------------------------------------------------------------------
    task test_flow;
        begin
            begin_test(12, "RTS flow control, no-flow DUT");
            do_reset;
            cfg_basic(0, C_RX | C_RTS);
            sel(0);
            #(200);
            chk("RTS ready when empty", rts_n_a, 1'b0);
            apb_rd(R_STATUS); chk("RTS status 1", rd[7], 1'b1);
            for (ci = 0; ci < 13; ci = ci + 1) ser_send_fmt(0, 8'h50 + ci);
            wait_rx(0, 13);
            #(200); chk("RTS still ready at 13", rts_n_a, 1'b0);
            ser_send_fmt(0, 8'h5D);
            wait_rx(0, 14);
            #(200); chk("RTS stop at 14", rts_n_a, 1'b1);
            apb_rd(R_STATUS); chk("RTS status 0", rd[7], 1'b0);
            apb_rd(R_DATA);
            #(200); chk("RTS ready at 13 again", rts_n_a, 1'b0);
            ser_send_fmt(0, 8'h5E);
            ser_send_fmt(0, 8'h5F);
            ser_send_fmt(0, 8'h60);
            wait_rx(0, 16);
            #(200); chk("RTS stop when full", rts_n_a, 1'b1);
            wr(R_CTRL, C_RX);                       // RTS_EN off
            #(200); chk("RTS_EN=0 -> ready", rts_n_a, 1'b0);
            wr(R_CTRL, C_RTS);                      // RX off, RTS_EN on
            wr(R_CMD, 32'h2);
            #(300); chk("RX off -> not ready", rts_n_a, 1'b1);
            wr(R_CTRL, C_RX | C_RTS);
            #(300); chk("RX on -> ready", rts_n_a, 1'b0);

            // DUT B has no flow control: RTS fixed low, CTS ignored
            cfg_basic(1, C_TX | C_RX | C_CTS | C_RTS);
            sel(1);
            cts_drv[1] = 1'b1;
            wr(R_DATA, 32'h42);
            wait_mon(1, 1);
            chk("B ignores CTS", mon_d[MAXM], 8'h42);
            chk("B RTS low", rts_n_b, 1'b0);
            for (ci = 0; ci < 4; ci = ci + 1) ser_send_fmt(1, 8'h10 + ci);
            wait_rx(1, 4);
            #(200); chk("B RTS low when full", rts_n_b, 1'b0);
            apb_rd(R_STATUS); chk("B STATUS CTS/RTS", rd[7:6], 2'b01);
            cts_drv[1] = 1'b0;

            // CTS: a running frame is never cut
            cfg_basic(0, C_TX | C_CTS);
            sel(0);
            wr(R_DATA, 32'h61); wr(R_DATA, 32'h62);
            #(3 * 640.0);
            cts_drv[0] = 1'b1;
            wait_mon(0, 1);
            #(40 * 640.0);
            chk("CTS cuts after frame", mon_cnt[0], 1);
            chk("CTS frame intact", mon_d[0], 8'h61);
            chk("CTS frame ok", mon_ok[0], 1'b1);
            cts_drv[0] = 1'b0;
            wait_mon(0, 2);
            chk("CTS resumes", mon_d[1], 8'h62);
            // CTS_EN = 0: CTS pin ignored
            mon_clr(0);
            wr(R_CTRL, C_TX);
            cts_drv[0] = 1'b1;
            wr(R_DATA, 32'h63);
            wait_mon(0, 1);
            chk("CTS_EN=0 ignores pin", mon_d[0], 8'h63);
            cts_drv[0] = 1'b0;
        end
    endtask

    //--------------------------------------------------------------------------
    // TEST 13: loopback, break generation
    //--------------------------------------------------------------------------
    integer toggles;
    task test_loop_break;
        begin
            begin_test(13, "loopback and break generation");
            do_reset;
            cfg_basic(0, C_TX | C_RX | C_LOOP);
            set_fmt(0, 2, 2, 2);                    // 7O2
            sel(0);
            for (ci = 0; ci < 8; ci = ci + 1) begin
                txc[ci] = $random(seed);
                wr(R_DATA, {24'd0, txc[ci]});
            end
            // garbage on the pin must be ignored
            for (toggles = 0; toggles < 20; toggles = toggles + 1) begin
                rxd_drv[0] = ~rxd_drv[0];
                #(37.0);
            end
            rxd_drv[0] = 1'b1;
            wait_rx(0, 8);
            for (ci = 0; ci < 8; ci = ci + 1) begin
                apb_rd(R_DATA);
                chk("loopback data", rd, {24'd0, txc[ci] & 8'h7F});
            end
            chk("loop: txd pin quiet", mon_cnt[0], 0);
            chk("loop: txd high", txd_a, 1'b1);
            wr(R_CTRL, C_TX | C_RX);

            // break
            set_fmt(0, 3, 0, 1);
            mon_clr(0);
            wr(R_CTRL, C_TX | C_BRK);
            #(100);
            chk("break: txd low", txd_a, 1'b0);
            #(30 * 640.0);
            chk("break: still low", txd_a, 1'b0);
            wr(R_CTRL, C_TX);
            #(100);
            chk("break released", txd_a, 1'b1);
            #(5 * 640.0);
            wr(R_DATA, 32'h4D);
            wait_mon(0, mon_cnt[0] + 1);
            chk("char after break", mon_d[mon_cnt[0]-1], 8'h4D);
            chk("char after break ok", mon_ok[mon_cnt[0]-1], 1'b1);
        end
    endtask

    //--------------------------------------------------------------------------
    // TEST 14: link A <-> B, random formats and payload
    //--------------------------------------------------------------------------
    localparam NL = 150;
    reg [7:0] a2b [0:NL-1];
    reg [7:0] b2a [0:NL-1];
    integer ia, ib, ra, rb, guard, rnd, lk;
    integer lk_db, lk_par, lk_st;
    reg [7:0] mk;

    task test_link;
        begin
            begin_test(14, "link A <-> B, random formats, scoreboard");
            do_reset;
            for (lk = 0; lk < 4; lk = lk + 1) begin
                lk_db  = $random(seed) & 3;
                lk_par = ($random(seed) & 32'h7FFF) % 5;
                lk_st  = 1 + ($random(seed) & 1);
                if (lk == 0) begin lk_db = 3; lk_par = 0; lk_st = 1; end
                cfg_basic(0, C_TX | C_RX);
                cfg_basic(1, C_TX | C_RX);
                set_fmt(0, lk_db, lk_par, lk_st);
                set_fmt(1, lk_db, lk_par, lk_st);
                mk = fmask(lk_db);
                link_ab = 1'b1;
                for (ia = 0; ia < NL; ia = ia + 1) begin
                    a2b[ia] = $random(seed); b2a[ia] = $random(seed);
                end
                ia = 0; ib = 0; ra = 0; rb = 0; guard = 0;
                while ((ra < NL || rb < NL) && guard < 20000) begin
                    guard = guard + 1;
                    rnd = $random(seed);
                    // ---- A ----
                    sel(0);
                    apb_rd(R_STATUS);
                    if (!rd[3]) begin
                        apb_rd(R_DATA);
                        if (ra < NL) begin
                            if (rd !== {24'd0, b2a[ra] & mk}) begin
                                err_cnt = err_cnt + 1;
                                $display("[%0t] FAIL link B->A #%0d got %h exp %h", $time, ra, rd, b2a[ra] & mk);
                            end
                            chk_cnt = chk_cnt + 1;
                            ra = ra + 1;
                        end
                    end else if (!rd[0] && ia < NL && rnd[0]) begin
                        wr(R_DATA, {24'd0, a2b[ia]});
                        ia = ia + 1;
                    end
                    // ---- B ----
                    sel(1);
                    apb_rd(R_STATUS);
                    if (!rd[3]) begin
                        apb_rd(R_DATA);
                        if (rb < NL) begin
                            if (rd !== {24'd0, a2b[rb] & mk}) begin
                                err_cnt = err_cnt + 1;
                                $display("[%0t] FAIL link A->B #%0d got %h exp %h", $time, rb, rd, a2b[rb] & mk);
                            end
                            chk_cnt = chk_cnt + 1;
                            rb = rb + 1;
                        end
                    end else if (!rd[0] && ib < NL && rnd[1]) begin
                        wr(R_DATA, {24'd0, b2a[ib]});
                        ib = ib + 1;
                    end
                    if (rnd[7:4] == 4'd0) #(300.0);
                end
                chk("link A got all", ra, NL);
                chk("link B got all", rb, NL);
                sel(0); apb_rd(R_ISTAT); chk("link A no errors", rd & 32'h178, 32'h0);
                sel(1); apb_rd(R_ISTAT); chk("link B no errors", rd & 32'h178, 32'h0);
                // the TXD monitors saw the same frames, all with good parity/stop
                #(3 * 640.0);                          // monitors finish the 2nd stop bit
                chk("link mon A count", mon_cnt[0], NL);
                chk("link mon B count", mon_cnt[1], NL);
                link_ab = 1'b0;
                #(5 * 12 * 640.0);
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // TEST 15: link C -> A with hardware flow control
    //--------------------------------------------------------------------------
    localparam NF = 100;
    task test_flow_link;
        begin
            begin_test(15, "link C -> A with RTS/CTS, slow reader");
            do_reset;
            cfg_basic(0, C_RX | C_RTS);
            cfg_basic(2, C_TX | C_CTS);
            link_ca = 1'b1;
            saw_rts_high = 1'b0;
            sel(2);
            for (ci = 0; ci < NF; ci = ci + 1) wr(R_DATA, ci + 8'h80);
            ra = 0; guard = 0;
            while (ra < NF && guard < 4000) begin
                guard = guard + 1;
                #(25 * 640.0);                      // slow reader
                sel(0);
                apb_rd(R_STATUS);
                if (!rd[3]) begin
                    apb_rd(R_DATA);
                    chk("flow link data", rd, {24'd0, 8'h80 + ra[7:0]});
                    ra = ra + 1;
                end
            end
            chk("flow link all", ra, NF);
            apb_rd(R_ISTAT);
            chk("flow link: no OVR/FE/PE", rd & 32'h038 | rd & 32'h040, 32'h0);
            chk("RTS was used", saw_rts_high, 1'b1);
            link_ca = 1'b0;
        end
    endtask

    //--------------------------------------------------------------------------
    // TEST 16: deep FIFO (DUT C, 256 words)
    //--------------------------------------------------------------------------
    task test_deep;
        begin
            begin_test(16, "256-deep FIFOs, 9-bit levels");
            do_reset;
            set_baud(2, 2, 0);                       // 32 clock cycles per bit
            set_fmt(2, 3, 0, 1);
            sel(2);
            wr(R_CTRL, C_CTS);
            cts_drv[2] = 1'b1;
            wr(R_CTRL, C_CTS | C_TX);
            for (ci = 0; ci < 256; ci = ci + 1) wr(R_DATA, ci);
            apb_rd(R_FLVL);   chk("C tx lvl 256", rd[8:0], 256);
            apb_rd(R_STATUS); chk("C tx full", rd[0], 1'b1);
            wr(R_DATA, 32'hEE);
            apb_rd(R_FLVL);   chk("C tx still 256", rd[8:0], 256);
            apb_rd(R_ISTAT);  chk("C TX_OVF", rd[8], 1'b1);
            wr(R_ISTAT, 32'h100);
            mon_clr(2);
            cts_drv[2] = 1'b0;
            wait_mon(2, 256);
            wait_bits(2, 40);
            chk("C sent 256", mon_cnt[2], 256);
            for (ci = 0; ci < 256; ci = ci + 1)
                if (mon_d[2*MAXM + ci] !== ci[7:0] || mon_ok[2*MAXM + ci] !== 1'b1) begin
                    err_cnt = err_cnt + 1;
                    $display("[%0t] FAIL C tx #%0d = %h", $time, ci, mon_d[2*MAXM + ci]);
                end
            chk_cnt = chk_cnt + 1;

            // RX: 258 characters, 256 fit
            wr(R_CTRL, C_RX);
            bt_tx = 320.0;
            for (ci = 0; ci < 258; ci = ci + 1) ser_send(2, ci[7:0] ^ 8'h5A, 3, 0, 1, 0, 0);
            bt_tx = 640.0;
            #(1000.0);
            apb_rd(R_FLVL);   chk("C rx lvl 256", rd[24:16], 256);
            apb_rd(R_STATUS); chk("C rx full", rd[4], 1'b1);
            apb_rd(R_ISTAT);  chk("C OVR", rd[3], 1'b1);
            for (ci = 0; ci < 256; ci = ci + 1) begin
                apb_rd(R_DATA);
                if (rd !== {24'd0, ci[7:0] ^ 8'h5A}) begin
                    err_cnt = err_cnt + 1;
                    $display("[%0t] FAIL C rx #%0d = %h", $time, ci, rd);
                end
                chk_cnt = chk_cnt + 1;
            end
            apb_rd(R_STATUS); chk("C rx empty", rd[3], 1'b1);
        end
    endtask

    //--------------------------------------------------------------------------
    // TEST 17: reset during operation
    //--------------------------------------------------------------------------
    task test_reset_mid;
        begin
            begin_test(17, "reset in the middle of operation");
            do_reset;
            cfg_basic(0, C_TX | C_RX);
            sel(0);
            for (ci = 0; ci < 6; ci = ci + 1) wr(R_DATA, 32'hA0 + ci);
            // an RX frame is running while a TX frame is on the wire
            fork
                ser_send(0, 8'hFA, 3, 0, 1, 0, 0);
                begin
                    #(4 * 640.0);
                    rst_n = 1'b0;
                    rxd_drv[0] = 1'b1;
                    repeat (4) @(posedge clk);
                    chk("txd A high in mid-frame reset", txd_a, 1'b1);
                    #1 rst_n = 1'b1;
                end
            join
            #(50);
            chk("txd idle after reset", txd_a, 1'b1);
            #(40 * 640.0);
            sel(0);
            rdchk("STATUS after reset", R_STATUS, 32'h3F, 32'h0A);
            rdchk("FLVL after reset",   R_FLVL,   32'hFFFF_FFFF, 32'h0);
            rdchk("CTRL after reset",   R_CTRL,   32'hFFFF_FFFF, 32'h0);
            // enable RX with an idle line: nothing may appear
            set_baud(0, 4, 0);
            wr(R_CTRL, C_RX);
            #(60 * 640.0);
            rdchk("no false char", R_FLVL, 32'hFFFF_FFFF, 32'h0);
            rdchk("no false error", R_ISTAT, 32'h178, 32'h0);
            // the DUT still works
            ser_send_fmt(0, 8'hE1);
            wait_rx(0, 1);
            apb_rd(R_DATA); chk("works after reset", rd, 32'hE1);

            // RX disabled ignores a frame, then enabling does not produce a char
            wr(R_CTRL, 32'h0);
            ser_send_fmt(0, 8'h55);
            wr(R_CTRL, C_RX);
            #(30 * 640.0);
            rdchk("RX_EN=0 ignored frame", R_FLVL, 32'hFFFF_FFFF, 32'h0);
            // DUT B: reset values give an enabled UART right away
            do_reset;
            sel(1);
            wr(R_DATA, 32'h2B);
            wait_mon(1, 1);
            chk("B tx from reset", mon_d[MAXM], 8'h2B);
            // line held low during reset and after: one BREAK, no stream
            rst_n = 1'b0; rxd_drv[1] = 1'b0;
            repeat (4) @(posedge clk);
            #1 rst_n = 1'b1;
            #(40 * 640.0);
            rxd_drv[1] = 1'b1;
            #(5 * 640.0);
            apb_rd(R_FLVL); chk("low at reset: one char", rd[24:16], 1);
            apb_rd(R_DATA); chk("low at reset: break", rd, 32'h0000_0600);
        end
    endtask

    //--------------------------------------------------------------------------
    // TEST 18: random register stress with a shadow model
    //--------------------------------------------------------------------------
    reg [5:0]  s_ctrl, s_frame;
    reg [11:0] s_div;
    reg [3:0]  s_frac;
    reg [8:0]  s_ien;
    reg [15:0] s_fctl, s_tmo;
    reg [31:0] rv, sm, wv;
    reg [3:0]  rs;
    integer    ri, rsel;

    task apply_shadow;                                   // byte-strobe write
        input integer which;
        input [31:0]  v;
        input [3:0]   s;
        reg [31:0]    m, cur;
        begin
            m = {{8{s[3]}}, {8{s[2]}}, {8{s[1]}}, {8{s[0]}}};
            case (which)
                0: begin cur = s_ctrl;  cur = (cur & ~m) | (v & m); s_ctrl  = cur[5:0];  end
                1: begin cur = s_frame; cur = (cur & ~m) | (v & m); s_frame = cur[5:0];  end
                2: begin cur = {12'd0, s_frac, 4'd0, s_div};
                         cur = (cur & ~m) | (v & m);
                         s_div = cur[11:0]; s_frac = cur[19:16]; end
                3: begin cur = s_ien;   cur = (cur & ~m) | (v & m); s_ien   = cur[8:0];  end
                4: begin cur = s_fctl;  cur = (cur & ~m) | (v & m); s_fctl  = cur[15:0]; end
                default: begin cur = s_tmo; cur = (cur & ~m) | (v & m); s_tmo = cur[15:0]; end
            endcase
        end
    endtask

    task test_random_regs;
        begin
            begin_test(18, "random register stress (DUT C, shadow model)");
            do_reset;
            sel(2);
            s_ctrl = 0; s_frame = 6'd3; s_div = 12'd4; s_frac = 4'd0;
            s_ien = 0; s_fctl = 16'h0001; s_tmo = 0;
            for (ri = 0; ri < 600; ri = ri + 1) begin
                rsel = ($random(seed) & 32'h7FFF) % 6;
                wv   = $random(seed);
                rs   = $random(seed);
                // keep the UART quiet: no TX / RX / loop / break, no interrupts
                if (rsel == 0) begin wv = wv & 32'h0000_0018; end
                case (rsel)
                    0: begin apb_wr(R_CTRL, wv, rs);  apply_shadow(0, wv, rs); end
                    1: begin apb_wr(R_FRAME, wv, rs); apply_shadow(1, wv, rs); end
                    2: begin apb_wr(R_BAUD, wv, rs);  apply_shadow(2, wv, rs); end
                    3: begin apb_wr(R_IEN, wv, rs);   apply_shadow(3, wv, rs); end
                    4: begin apb_wr(R_FCTL, wv, rs);  apply_shadow(4, wv, rs); end
                    default: begin apb_wr(R_TMO, wv, rs); apply_shadow(5, wv, rs); end
                endcase
                // CTRL: only bits [4:3] can be set (wv masked), strobes may keep older bits
                apb_rd(R_CTRL);  chk("rnd CTRL",  rd, {26'd0, s_ctrl});
                apb_rd(R_FRAME); chk("rnd FRAME", rd, {26'd0, s_frame});
                apb_rd(R_BAUD);  chk("rnd BAUD",  rd, {12'd0, s_frac, 4'd0, s_div});
                apb_rd(R_IEN);   chk("rnd IEN",   rd, {23'd0, s_ien});
                apb_rd(R_FCTL);  chk("rnd FCTL",  rd, {16'd0, s_fctl});
                apb_rd(R_TMO);   chk("rnd TMO",   rd, {16'd0, s_tmo});
            end
            wr(R_IEN, 32'h0);
            chk("no X after stress", xerr_cnt, 0);
        end
    endtask

    //--------------------------------------------------------------------------
    // TEST 19: noise rejection (majority sampling)
    //--------------------------------------------------------------------------
    // A 30 ns pulse (shorter than one 16x tick = 40 ns) is placed at every
    // position of data bit 3 of an all-zero character. It can hit at most one
    // of the three samples: DUT A (majority) must always receive 0x00; DUT B
    // (single sample) must be hit at least once, proving the pulse really
    // reaches the sampling point.
    integer gl_off, gl_bad_a, gl_bad_b;

    task glitch_char;
        input integer n;
        input integer off;
        begin
            rxd_drv[n] = 1'b0;  #(640.0 * 4);               // start + d0..d2
            #(off);
            rxd_drv[n] = 1'b1;  #(30.0);                    // 30 ns pulse in d3
            rxd_drv[n] = 1'b0;  #(640.0 - off - 30.0);
            #(640.0 * 4);                                   // d4..d7
            rxd_drv[n] = 1'b1;  #(640.0 * 2);               // stop + idle
        end
    endtask

    integer gl_bad_a1, gl_bad_b1;
    task glitch_ones;                                       // 0xFF with a 30 ns LOW pulse in d3
        input integer n;
        input integer off;
        begin
            rxd_drv[n] = 1'b0;  #(640.0);                   // start
            rxd_drv[n] = 1'b1;  #(640.0 * 3);               // d0..d2
            #(off);
            rxd_drv[n] = 1'b0;  #(30.0);                    // the pulse
            rxd_drv[n] = 1'b1;  #(640.0 - off - 30.0);
            #(640.0 * 6);                                   // d4..d7, stop, idle
        end
    endtask

    task test_noise;
        begin
            begin_test(19, "noise rejection: majority vs single sample");
            do_reset;
            cfg_basic(0, C_RX);
            cfg_basic(1, C_RX);
            gl_bad_a = 0; gl_bad_b = 0;
            for (gl_off = 100; gl_off < 540; gl_off = gl_off + 10) begin
                sel(0); glitch_char(0, gl_off);
                apb_rd(R_DATA); if (rd[7:0] !== 8'h00 || rd[10:8] !== 3'b000) gl_bad_a = gl_bad_a + 1;
                sel(1); glitch_char(1, gl_off);
                apb_rd(R_DATA); if (rd[7:0] !== 8'h00 || rd[10:8] !== 3'b000) gl_bad_b = gl_bad_b + 1;
            end
            gl_bad_a1 = 0; gl_bad_b1 = 0;
            for (gl_off = 100; gl_off < 540; gl_off = gl_off + 10) begin
                sel(0); glitch_ones(0, gl_off);
                apb_rd(R_DATA); if (rd[7:0] !== 8'hFF || rd[10:8] !== 3'b000) gl_bad_a1 = gl_bad_a1 + 1;
                sel(1); glitch_ones(1, gl_off);
                apb_rd(R_DATA); if (rd[7:0] !== 8'hFF || rd[10:8] !== 3'b000) gl_bad_b1 = gl_bad_b1 + 1;
            end
            chk("majority: no bad char (ones)", gl_bad_a1, 0);
            if (gl_bad_b1 == 0) fail("single sample never hit by low pulse");
            chk_cnt = chk_cnt + 1;
            chk("majority: no bad char", gl_bad_a, 0);
            if (gl_bad_b == 0) fail("single sample never hit by glitch");
            chk_cnt = chk_cnt + 1;
            $display("     single-sample DUT corrupted %0d of 44 chars, majority DUT %0d", gl_bad_b, gl_bad_a);
        end
    endtask

    //--------------------------------------------------------------------------
    // TEST 20: DMA request hooks, format captured at the start of a frame
    //--------------------------------------------------------------------------
    task test_dma_fmt;
        begin
            begin_test(20, "DMA hooks, format latched mid-frame");
            do_reset;
            cfg_basic(0, C_TX | C_RX | C_CTS);
            sel(0);
            // ---- RX request: level >= RX_TRIG, not masked by INT_EN
            wr(R_FCTL, 32'h0000_0203);                 // RX_TRIG = 3, TX_TRIG = 2
            #(200);
            chk("dma_rx low (empty)", dma_rx_a, 1'b0);
            chk("dma_tx high (room)", dma_tx_a, 1'b1);
            for (ci = 0; ci < 2; ci = ci + 1) ser_send_fmt(0, 8'h10 + ci);
            wait_rx(0, 2);
            #(200); chk("dma_rx low at 2", dma_rx_a, 1'b0);
            ser_send_fmt(0, 8'h12);
            wait_rx(0, 3);
            #(200); chk("dma_rx high at 3", dma_rx_a, 1'b1);
            chk("irq stays low (IEN=0)", irq_a, 1'b0);
            apb_rd(R_DATA);
            #(200); chk("dma_rx low after read", dma_rx_a, 1'b0);
            wr(R_CMD, 32'h2);
            // ---- TX request: TX_EN and level <= TX_TRIG
            cts_drv[0] = 1'b1;                          // hold the transmitter
            #(2 * 640.0);
            for (ci = 0; ci < 4; ci = ci + 1) wr(R_DATA, 32'h20 + ci);
            #(200); chk("dma_tx low at 4 queued", dma_tx_a, 1'b0);
            mon_clr(0);
            cts_drv[0] = 1'b0;
            wait_mon(0, 2);
            #(200); chk("dma_tx high when <= 2", dma_tx_a, 1'b1);
            wait_mon(0, 4);
            wr(R_CTRL, C_RX | C_CTS);                   // TX_EN off
            #(200); chk("dma_tx low when TX_EN=0", dma_tx_a, 1'b0);
            wr(R_CTRL, C_TX | C_RX | C_CTS);
            // ---- RX: FRAME rewritten in the middle of a frame must not matter
            set_fmt(0, 3, 0, 1);
            wr(R_CMD, 32'h2);
            fork
                ser_send(0, 8'hA6, 3, 0, 1, 0, 0);
                begin
                    #(3.2 * 640.0);
                    apb_wr(R_FRAME, frame_word(0, 2, 2), 4'hF);     // 5 bits, odd parity, 2 stop
                end
            join
            wait_rx(0, 1);
            apb_rd(R_DATA);  chk("rx frame kept old format", rd, 32'hA6);
            apb_rd(R_ISTAT); chk("rx no flags", rd & 32'h178, 32'h0);
            // ---- TX: same for the transmitter
            set_fmt(0, 3, 0, 1);
            mon_clr(0);
            wr(R_DATA, 32'h5C);
            #(3.2 * 640.0);
            apb_wr(R_FRAME, frame_word(0, 2, 2), 4'hF);
            wait_mon(0, 1);
            #(3 * 640.0);
            chk("tx frame kept old format", mon_d[0], 8'h5C);
            chk("tx frame ok",              mon_ok[0], 1'b1);
            chk("tx one frame",             mon_cnt[0], 1);
            set_fmt(0, 3, 0, 1);
        end
    endtask

    //--------------------------------------------------------------------------
    // TEST 21: INT_STAT write-1-to-clear keeps the bits that were not written
    //--------------------------------------------------------------------------
    task test_w1c;
        begin
            begin_test(21, "INT_STAT W1C: untouched bits stay");
            do_reset;
            cfg_basic(0, C_CTS);
            sel(0);
            cts_drv[0] = 1'b1;
            wr(R_CTRL, C_CTS | C_TX);
            for (ci = 0; ci < 16; ci = ci + 1) wr(R_DATA, 32'h30 + ci);
            wr(R_DATA, 32'hEE);                               // TX_OVF
            cts_drv[0] = 1'b0;
            wait_tx_idle(0);                                  // TX_DONE
            #(2 * 640.0);
            apb_rd(R_ISTAT); chk("two sticky bits set", rd & 32'h180, 32'h180);
            wr(R_ISTAT, 32'h0000_0100);                       // clear TX_OVF only
            apb_rd(R_ISTAT); chk("TX_DONE kept", rd & 32'h180, 32'h080);
            wr(R_ISTAT, 32'h0);                               // writing 0 clears nothing
            apb_rd(R_ISTAT); chk("zero write keeps TX_DONE", rd & 32'h180, 32'h080);
            wr(R_ISTAT, 32'h0000_0001);                       // a level bit clears nothing
            apb_rd(R_ISTAT); chk("level write keeps TX_DONE", rd & 32'h180, 32'h080);
            wr(R_ISTAT, 32'h0000_0080);
            apb_rd(R_ISTAT); chk("TX_DONE cleared", rd & 32'h180, 32'h0);
        end
    endtask

    //--------------------------------------------------------------------------
    // Main
    //--------------------------------------------------------------------------
    initial begin
        for (w = 0; w < 3; w = w + 1) begin
            fmt_db[w] = 3; fmt_par[w] = 0; fmt_st[w] = 1;
            cur_div[w] = 4; cur_frac[w] = 0; cur_bt[w] = 640.0;
        end
        edge_n = 0;
        rst_n = 1'b0;
        repeat (8) @(posedge clk);
        #1 rst_n = 1'b1;
        repeat (4) @(posedge clk);

        quick = $test$plusargs("quick");           // +quick skips the slow tests
        test_baud;
        test_reset_state;
        test_registers;
        test_ro_scan;
        test_apb;
        test_tx_timing;
        if (!quick) test_tx_formats;
        test_tx_fifo;
        if (!quick) test_rx_formats;
        test_rx_errors;
        test_rx_fifo;
        test_flow;
        test_loop_break;
        if (!quick) test_link;
        if (!quick) test_flow_link;
        if (!quick) test_deep;
        test_reset_mid;
        test_random_regs;
        test_noise;
        test_dma_fmt;
        test_w1c;

        $display("");
        $display("checks: %0d   errors: %0d   X-cycles: %0d", chk_cnt, err_cnt, xerr_cnt);
        if (err_cnt == 0 && xerr_cnt == 0) $display("TB RESULT: PASS");
        else                               $display("TB RESULT: FAIL");
        $finish;
    end

endmodule
