//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_crc.v
//  Module      : tb_nexa_crc
//  Description : Self-checking testbench for nexa_apb_crc. Prints
//                "TB RESULT: PASS" or "TB RESULT: FAIL".
//  DUTs        : A  UNROLL 8, queue 4     B  UNROLL 1, queue 2
//                C  UNROLL 4, queue 8     D  UNROLL 2, queue 4
//                E  nexa_crc_slot, the SoC wrapper (test 14)
//  Golden data : (1) the 15 catalogue check values of "123456789"
//                (2) a bit-serial reference model written in this testbench
//                    (textbook right-aligned algorithm, independent of the
//                    left-justified hardware structure)
//  Tests       : 1  reset values, ID / CAP, result after reset
//                2  default CRC-32 straight from reset (byte writes)
//                3  catalogue sweep on every DUT (mixed write sizes); on A all
//                   four write patterns (bytes / words / mixed / random)
//                4  random width / polynomial / init / reflect / XOR / length
//                5  INIT keeps program order with the data around it
//                6  queue overflow sets OVR, no hang, normal operation afterwards
//                7  configuration lock while busy (CFGERR, value unchanged)
//                8  unsupported PSTRB is ignored and flagged (BADSTRB)
//                9  PSLVERR cases
//                10 busy time of one word = 32 / UNROLL clocks
//                11 DATA read = RESULT read
//                12 sticky flags (OVR / CFGERR / BADSTRB) clear independently;
//                   W1C needs PSTRB[1]; writing 0 clears nothing
//                13 CTRL write without PSTRB[0] must not issue INIT
//                14 nexa_crc_slot on a 32-slot bus: reachable only at its slot,
//                   no response elsewhere, end-to-end CRC-32 through it
//                (end) simulation-only assertions of every DUT must report 0
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_crc;

    //--------------------------------------------------------------------------
    // Clock / reset
    //--------------------------------------------------------------------------
    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    //--------------------------------------------------------------------------
    // APB master (one bus, four targets)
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

    wire [31:0] prdata  = (tgt == 0) ? prdata_a  : (tgt == 1) ? prdata_b  :
                          (tgt == 2) ? prdata_c  : prdata_d;
    wire        pslverr = (tgt == 0) ? pslverr_a : (tgt == 1) ? pslverr_b :
                          (tgt == 2) ? pslverr_c : pslverr_d;

    nexa_apb_crc #(.FIFO_AW(2), .UNROLL(8)) dut_a (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_a), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_a), .pready(pready_a), .pslverr(pslverr_a)
    );

    nexa_apb_crc #(.FIFO_AW(1), .UNROLL(1)) dut_b (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_b), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_b), .pready(pready_b), .pslverr(pslverr_b)
    );

    nexa_apb_crc #(.FIFO_AW(3), .UNROLL(4)) dut_c (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_c), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_c), .pready(pready_c), .pslverr(pslverr_c)
    );

    nexa_apb_crc #(.FIFO_AW(2), .UNROLL(2)) dut_d (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_d), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_d), .pready(pready_d), .pslverr(pslverr_d)
    );

    //--------------------------------------------------------------------------
    // E: the SoC wrapper nexa_crc_slot on a 32-slot bus (test 14)
    //--------------------------------------------------------------------------
    localparam SL_N    = 32;
    localparam SL_SLOT = 20;                         // NEXA_APB_CRC
    localparam [SL_N*32-1:0] SL_DMASK = {{(SL_N*32-32){1'b0}}, 32'hFFFF_FFFF} << (SL_SLOT*32);

    reg  [SL_N-1:0]    sl_psel    = {SL_N{1'b0}};
    reg                sl_penable = 1'b0, sl_pwrite = 1'b0;
    reg  [11:0]        sl_paddr   = 12'd0;
    reg  [31:0]        sl_pwdata  = 32'd0;
    reg  [3:0]         sl_pstrb   = 4'hF;
    wire [SL_N-1:0]    sl_pready, sl_pslverr;
    wire [SL_N*32-1:0] sl_prdata;
    reg  [31:0]        sl_rd;
    reg                sl_err;
    reg  [SL_N-1:0]    sl_x_rdy, sl_x_err;            // responses seen outside the slot
    reg                sl_x_dat;

    nexa_crc_slot #(.NUM_SLOTS(SL_N), .SLOT(SL_SLOT), .FIFO_AW(1), .UNROLL(4)) dut_e (
        .clk(clk), .rst_n(rst_n),
        .apb_psel_i(sl_psel), .apb_penable_i(sl_penable), .apb_pwrite_i(sl_pwrite),
        .apb_paddr_i(sl_paddr), .apb_pwdata_i(sl_pwdata), .apb_pstrb_i(sl_pstrb),
        .apb_pready_o(sl_pready), .apb_pslverr_o(sl_pslverr), .apb_prdata_o(sl_prdata)
    );

    // one APB transfer on slot "slot"; captures the data/error of that slot and
    // everything the wrapper drives on the OTHER slots
    task sl_xfer(input integer slot, input w, input [11:0] a, input [31:0] d, input [3:0] st);
        begin
            @(posedge clk); #1;
            sl_psel = {SL_N{1'b0}}; sl_psel[slot] = 1'b1;
            sl_penable = 1'b0; sl_pwrite = w; sl_paddr = a; sl_pwdata = d; sl_pstrb = st;
            @(posedge clk); #1;
            sl_penable = 1'b1;
            @(negedge clk);
            sl_rd    = sl_prdata[slot*32 +: 32];
            sl_err   = sl_pslverr[slot];
            sl_x_rdy = sl_pready  & ~({{(SL_N-1){1'b0}}, 1'b1} << SL_SLOT);
            sl_x_err = sl_pslverr & ~({{(SL_N-1){1'b0}}, 1'b1} << SL_SLOT);
            sl_x_dat = |(sl_prdata & ~SL_DMASK);
            @(posedge clk); #1;
            sl_psel = {SL_N{1'b0}}; sl_penable = 1'b0; sl_pwrite = 1'b0;
        end
    endtask

    task sl_wait_room;                                // STATUS.QUEUE_FULL (bit 2)
        integer n;
        begin
            n = 0; sl_rd = 32'd4;
            while (sl_rd[2] && n < 6000) begin
                sl_xfer(SL_SLOT, 1'b0, 12'h01C, 32'd0, 4'hF);
                n = n + 1;
            end
        end
    endtask

    task sl_wait_idle;                                // STATUS.BUSY (bit 0)
        integer n;
        begin
            n = 0; sl_rd = 32'd1;
            while (sl_rd[0] && n < 6000) begin
                sl_xfer(SL_SLOT, 1'b0, 12'h01C, 32'd0, 4'hF);
                n = n + 1;
            end
        end
    endtask

    // clocks the engine is busy, per DUT (test 10)
    integer bc_a = 0, bc_b = 0, bc_c = 0, bc_d = 0;
    always @(posedge clk) begin
        if (dut_a.eng_busy) bc_a = bc_a + 1;
        if (dut_b.eng_busy) bc_b = bc_b + 1;
        if (dut_c.eng_busy) bc_c = bc_c + 1;
        if (dut_d.eng_busy) bc_d = bc_d + 1;
    end

    //--------------------------------------------------------------------------
    // Bookkeeping
    //--------------------------------------------------------------------------
    integer    err_cnt = 0;
    integer    chk_cnt = 0;
    integer    test_id = 0;
    integer    seed    = 32'h1357_9BDF;
    reg [31:0] rd;
    reg        err;

    task check(input [399:0] name, input [31:0] got, input [31:0] exp);
        begin
            chk_cnt = chk_cnt + 1;
            if (got !== exp) begin
                err_cnt = err_cnt + 1;
                $display("[%0t] FAIL (test %0d, dut %0d) %0s : got 0x%08h, expected 0x%08h",
                         $time, test_id, tgt, name, got, exp);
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

    task wait_clk(input integer n);
        begin repeat (n) @(posedge clk); end
    endtask

    task rdchk(input [11:0] a, input [31:0] e, input [399:0] n);
        begin
            apb_read(a);
            check(n, rd, e);
        end
    endtask

    //--------------------------------------------------------------------------
    // Register offsets
    //--------------------------------------------------------------------------
    localparam [11:0] R_CFG = 12'h000, R_POLY = 12'h004, R_INIT = 12'h008,
                      R_XOR = 12'h00C, R_DATA = 12'h010, R_RES  = 12'h014,
                      R_CTRL = 12'h018, R_STATUS = 12'h01C, R_FSTAT = 12'h020,
                      R_ID = 12'hF00, R_CAP = 12'hF04;

    // poll STATUS.BUSY (bit 0) until it drops
    task wait_idle;
        integer n;
        begin
            n = 0; rd = 32'd1;
            while (rd[0] && n < 6000) begin
                apb_read(R_STATUS);
                n = n + 1;
            end
            if (n >= 6000) check("BUSY timeout", 1, 0);
        end
    endtask

    // poll STATUS.QUEUE_FULL (bit 2) until there is room
    task wait_room;
        integer n;
        begin
            n = 0; rd = 32'd4;
            while (rd[2] && n < 6000) begin
                apb_read(R_STATUS);
                n = n + 1;
            end
            if (n >= 6000) check("QUEUE_FULL timeout", 1, 0);
        end
    endtask

    //--------------------------------------------------------------------------
    // Reference model (textbook, right-aligned, bit-serial)
    //--------------------------------------------------------------------------
    reg [7:0] msg [0:127];
    integer   mlen;

    function [7:0] rev8f;
        input [7:0] x;
        integer i;
        begin
            for (i = 0; i < 8; i = i + 1) rev8f[7-i] = x[i];
        end
    endfunction

    function [31:0] revw;
        input [31:0] x;
        input [5:0]  w;
        integer i;
        begin
            revw = 32'd0;
            for (i = 0; i < 32; i = i + 1)
                if (i < w) revw[w-1-i] = x[i];
        end
    endfunction

    function [31:0] ref_crc;
        input [5:0]  w;
        input [31:0] poly;
        input [31:0] init;
        input        refin;
        input        refout;
        input [31:0] xorout;
        integer i, j;
        reg [31:0] c, mask, pl;
        reg [7:0]  b;
        reg        fb;
        begin
            mask = (w == 6'd32) ? 32'hFFFF_FFFF : ((32'd1 << w) - 32'd1);
            c    = init & mask;
            pl   = poly & mask;
            for (i = 0; i < mlen; i = i + 1) begin
                b = msg[i];
                if (refin) b = rev8f(b);
                for (j = 7; j >= 0; j = j - 1) begin
                    fb = c[w-1] ^ b[j];
                    c  = (c << 1) & mask;
                    if (fb) c = c ^ pl;
                end
            end
            if (refout) c = revw(c, w);
            ref_crc = (c ^ xorout) & mask;
        end
    endfunction

    //--------------------------------------------------------------------------
    // Driving the DUT
    //--------------------------------------------------------------------------
    task set_check_msg;                           // "123456789"
        integer i;
        begin
            for (i = 0; i < 9; i = i + 1) msg[i] = 8'h31 + i;
            mlen = 9;
        end
    endtask

    task prog_cfg(input [1:0] ws, input ri, input ro,
                 input [31:0] poly, input [31:0] init, input [31:0] xorv);
        begin
            wait_idle;
            apb_write(R_CFG,  {28'd0, ro, ri, ws}, 4'hF);
            apb_write(R_POLY, poly, 4'hF);
            apb_write(R_INIT, init, 4'hF);
            apb_write(R_XOR,  xorv, 4'hF);
        end
    endtask

    task init_crc;
        begin apb_write(R_CTRL, 32'h1, 4'hF); end
    endtask

    // feed msg[0 .. mlen-1]; mode 0 bytes, 1 words, 2 mixed 1..4, 3 random sizes
    task feed(input integer mode);
        integer i, k, nb;
        reg [31:0] word;
        reg [3:0]  strb;
        begin
            i = 0;
            while (i < mlen) begin
                case (mode)
                    0:       nb = 1;
                    1:       nb = 4;
                    2:       nb = (i % 4) + 1;
                    default: nb = ({$random(seed)} % 4) + 1;
                endcase
                if (nb > mlen - i) nb = mlen - i;
                word = 32'd0;
                for (k = 0; k < nb; k = k + 1)
                    word = word | ({24'd0, msg[i + k]} << (8 * k));
                strb = (nb == 1) ? 4'b0001 : (nb == 2) ? 4'b0011 :
                       (nb == 3) ? 4'b0111 : 4'b1111;
                wait_room;
                apb_write(R_DATA, word, strb);
                i = i + nb;
            end
        end
    endtask

    // one catalogue entry: program, feed "123456789", compare with the published
    // check value AND with the reference model
    task run_alg(input [5:0] w, input [31:0] poly, input [31:0] init,
                 input ri, input ro, input [31:0] xorv, input [31:0] chk,
                 input integer mode, input [399:0] name);
        reg [1:0] ws;
        begin
            ws = (w >> 3) - 6'd1;
            set_check_msg;
            prog_cfg(ws, ri, ro, poly, init, xorv);
            init_crc;
            feed(mode);
            wait_idle;
            apb_read(R_RES);
            check(name, rd, chk);
            check(name, rd, ref_crc(w, poly, init, ri, ro, xorv));
        end
    endtask

    task run_catalogue(input integer mode);
        begin
            run_alg(6'd32, 32'h04C11DB7, 32'hFFFFFFFF, 1, 1, 32'hFFFFFFFF, 32'hCBF43926, mode, "CRC-32/ISO-HDLC");
            run_alg(6'd32, 32'h04C11DB7, 32'hFFFFFFFF, 0, 0, 32'h00000000, 32'h0376E6E7, mode, "CRC-32/MPEG-2");
            run_alg(6'd32, 32'h1EDC6F41, 32'hFFFFFFFF, 1, 1, 32'hFFFFFFFF, 32'hE3069283, mode, "CRC-32C");
            run_alg(6'd16, 32'h8005,     32'h0000,     1, 1, 32'h0000,     32'hBB3D,     mode, "CRC-16/ARC");
            run_alg(6'd16, 32'h1021,     32'hFFFF,     0, 0, 32'h0000,     32'h29B1,     mode, "CRC-16/CCITT-FALSE");
            run_alg(6'd16, 32'h1021,     32'h0000,     0, 0, 32'h0000,     32'h31C3,     mode, "CRC-16/XMODEM");
            run_alg(6'd16, 32'h1021,     32'h0000,     1, 1, 32'h0000,     32'h2189,     mode, "CRC-16/KERMIT");
            run_alg(6'd16, 32'h1021,     32'hFFFF,     1, 1, 32'h0000,     32'h6F91,     mode, "CRC-16/MCRF4XX (MAVLink)");
            run_alg(6'd16, 32'h1021,     32'hFFFF,     1, 1, 32'hFFFF,     32'h906E,     mode, "CRC-16/X-25");
            run_alg(6'd16, 32'h8005,     32'hFFFF,     1, 1, 32'h0000,     32'h4B37,     mode, "CRC-16/MODBUS");
            run_alg(6'd8,  32'h07,       32'h00,       0, 0, 32'h00,       32'hF4,       mode, "CRC-8/SMBUS");
            run_alg(6'd8,  32'hD5,       32'h00,       0, 0, 32'h00,       32'hBC,       mode, "CRC-8/DVB-S2 (CRSF, MSP)");
            run_alg(6'd8,  32'h31,       32'h00,       1, 1, 32'h00,       32'hA1,       mode, "CRC-8/MAXIM");
            run_alg(6'd24, 32'h864CFB,   32'hB704CE,   0, 0, 32'h000000,   32'h21CF02,   mode, "CRC-24/OPENPGP");
            run_alg(6'd24, 32'h00065B,   32'h555555,   1, 1, 32'h000000,   32'hC25A56,   mode, "CRC-24/BLE");
        end
    endtask

    // random parameters / message; the junk above the width in POLY / INIT / XOROUT
    // is deliberately left in: the hardware must ignore it
    task run_random(input integer n);
        integer t, i, md;
        reg [1:0]  ws;
        reg [5:0]  w;
        reg [31:0] poly, init, xorv;
        reg        ri, ro;
        begin
            for (t = 0; t < n; t = t + 1) begin
                ws   = $random(seed);
                w    = 6'd8 * (ws + 6'd1);
                poly = $random(seed);
                init = $random(seed);
                xorv = $random(seed);
                ri   = $random(seed);
                ro   = $random(seed);
                mlen = {$random(seed)} % 41;
                for (i = 0; i < mlen; i = i + 1) msg[i] = $random(seed);
                md   = {$random(seed)} % 4;
                prog_cfg(ws, ri, ro, poly, init, xorv);
                init_crc;
                feed(md);
                wait_idle;
                apb_read(R_RES);
                check("random vs reference model", rd, ref_crc(w, poly, init, ri, ro, xorv));
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // Test sequence
    //--------------------------------------------------------------------------
    integer ti, i;
    reg [31:0] r1;

    initial begin
        wait_clk(5);
        #1 rst_n = 1'b1;
        wait_clk(3);

        //======================================================================
        begin_test(1, "reset values, ID / CAP");
        for (ti = 0; ti < 4; ti = ti + 1) begin
            tgt = ti;
            rdchk(R_CFG,    32'h0000_000F, "CFG reset (32 bit, reflect in/out)");
            rdchk(R_POLY,   32'h04C1_1DB7, "POLY reset");
            rdchk(R_INIT,   32'hFFFF_FFFF, "INIT reset");
            rdchk(R_XOR,    32'hFFFF_FFFF, "XOROUT reset");
            rdchk(R_STATUS, 32'h0000_0002, "STATUS reset (queue empty)");
            rdchk(R_FSTAT,  32'h0000_0000, "FSTAT reset");
            rdchk(R_ID,     32'h4352_2001, "ID");
            rdchk(R_RES,    32'hFFFF_FFFF, "RESULT after reset");
            rdchk(R_CTRL,   32'h0000_0000, "CTRL reads 0");
        end
        tgt = 0; rdchk(R_CAP, 32'h0000_0802, "A CAP");
        tgt = 1; rdchk(R_CAP, 32'h0000_0101, "B CAP");
        tgt = 2; rdchk(R_CAP, 32'h0000_0403, "C CAP");
        tgt = 3; rdchk(R_CAP, 32'h0000_0202, "D CAP");

        //======================================================================
        begin_test(2, "default CRC-32 straight from reset (byte writes)");
        for (ti = 0; ti < 4; ti = ti + 1) begin
            tgt = ti;
            set_check_msg;
            init_crc;
            feed(0);
            wait_idle;
            rdchk(R_RES, 32'hCBF43926, "CRC-32 of 123456789 with reset config");
        end

        //======================================================================
        begin_test(3, "catalogue sweep (15 algorithms) on every DUT");
        for (ti = 0; ti < 4; ti = ti + 1) begin
            tgt = ti;
            run_catalogue(2);                        // mixed write sizes
        end
        tgt = 0;
        run_catalogue(0);                            // bytes only
        run_catalogue(1);                            // words (+ tail bytes)
        run_catalogue(3);                            // random sizes

        //======================================================================
        begin_test(4, "random width/poly/init/reflect/XOR/length");
        for (ti = 0; ti < 4; ti = ti + 1) begin
            tgt = ti;
            run_random(25);
        end

        //======================================================================
        begin_test(5, "INIT keeps program order");
        tgt = 0;
        prog_cfg(2'd3, 1'b1, 1'b1, 32'h04C11DB7, 32'hFFFFFFFF, 32'hFFFFFFFF);
        init_crc;
        apb_write(R_DATA, 32'h3433_3231, 4'hF);      // "1234"
        init_crc;                                    // queued behind the data above
        apb_write(R_DATA, 32'h3837_3635, 4'hF);      // "5678"
        apb_write(R_DATA, 32'h0000_0039, 4'h1);      // "9"
        wait_idle;
        msg[0] = "5"; msg[1] = "6"; msg[2] = "7"; msg[3] = "8"; msg[4] = "9"; mlen = 5;
        apb_read(R_RES);
        check("CRC of 56789 only (INIT applied in order)", rd,
              ref_crc(6'd32, 32'h04C11DB7, 32'hFFFFFFFF, 1'b1, 1'b1, 32'hFFFFFFFF));
        apb_read(R_STATUS);
        check("no overflow", rd[8], 0);

        //======================================================================
        begin_test(6, "queue overflow sets OVR, no hang");
        tgt = 1;                                     // UNROLL 1, queue of 2
        prog_cfg(2'd3, 1'b1, 1'b1, 32'h04C11DB7, 32'hFFFFFFFF, 32'hFFFFFFFF);
        init_crc;
        for (i = 0; i < 8; i = i + 1)                // no flow control
            apb_write(R_DATA, 32'h0403_0201, 4'hF);
        apb_read(R_STATUS);
        check("OVR set", rd[8], 1);
        wait_idle;
        apb_write(R_STATUS, 32'h0000_0700, 4'hF);    // W1C
        apb_read(R_STATUS);
        check("OVR cleared", rd[10:8], 3'b000);
        run_alg(6'd32, 32'h04C11DB7, 32'hFFFFFFFF, 1, 1, 32'hFFFFFFFF, 32'hCBF43926, 2,
                "works normally after an overflow");

        //======================================================================
        begin_test(7, "configuration lock while busy");
        tgt = 1;
        prog_cfg(2'd3, 1'b1, 1'b1, 32'h04C11DB7, 32'hFFFFFFFF, 32'hFFFFFFFF);
        init_crc;
        apb_write(R_DATA, 32'h0403_0201, 4'hF);      // 32 clocks of work on B
        apb_write(R_POLY, 32'h1234_5678, 4'hF);      // must be ignored
        apb_write(R_CFG,  32'h0000_0000, 4'hF);      // must be ignored
        apb_read(R_STATUS);
        check("BUSY while working", rd[0], 1);
        wait_idle;
        rdchk(R_POLY, 32'h04C1_1DB7, "POLY unchanged");
        rdchk(R_CFG,  32'h0000_000F, "CFG unchanged");
        apb_read(R_STATUS);
        check("CFGERR set", rd[9], 1);
        apb_write(R_STATUS, 32'h0000_0200, 4'hF);
        apb_read(R_STATUS);
        check("CFGERR cleared", rd[9], 0);
        apb_write(R_POLY, 32'h1234_5678, 4'hF);      // idle: accepted
        rdchk(R_POLY, 32'h1234_5678, "POLY writable when idle");
        apb_write(R_POLY, 32'h04C1_1DB7, 4'hF);

        //======================================================================
        begin_test(8, "unsupported PSTRB is ignored and flagged");
        tgt = 0;
        prog_cfg(2'd3, 1'b1, 1'b1, 32'h04C11DB7, 32'hFFFFFFFF, 32'hFFFFFFFF);
        init_crc;
        wait_idle;
        apb_write(R_DATA, 32'h1111_1111, 4'b0010);
        apb_write(R_DATA, 32'h2222_2222, 4'b0101);
        apb_write(R_DATA, 32'h3333_3333, 4'b1011);
        wait_idle;
        apb_read(R_STATUS);
        check("BADSTRB set", rd[10], 1);
        rdchk(R_RES, 32'h0000_0000, "CRC untouched (INIT only)");
        apb_write(R_STATUS, 32'h0000_0400, 4'hF);
        apb_read(R_STATUS);
        check("BADSTRB cleared", rd[10], 0);

        //======================================================================
        begin_test(9, "PSLVERR");
        tgt = 0;
        apb_write(R_RES, 32'h0, 4'hF);    check("write RESULT",   err, 1);
        apb_write(R_FSTAT, 32'h0, 4'hF);  check("write FSTAT",    err, 1);
        apb_write(R_ID, 32'h0, 4'hF);     check("write ID",       err, 1);
        apb_write(R_CAP, 32'h0, 4'hF);    check("write CAP",      err, 1);
        apb_read(12'h100);                check("unmapped 0x100", err, 1);
        apb_read(12'h011);                check("unaligned",      err, 1);
        apb_read(12'hF08);                check("unmapped 0xF08", err, 1);
        apb_read(R_DATA);                 check("read DATA ok",   err, 0);
        apb_write(R_STATUS, 32'h0, 4'hF); check("write STATUS ok", err, 0);
        apb_write(R_CTRL, 32'h0, 4'hF);   check("write CTRL ok",  err, 0);

        //======================================================================
        begin_test(10, "busy time of one word = 32 / UNROLL clocks");
        for (ti = 0; ti < 4; ti = ti + 1) begin
            tgt = ti;
            prog_cfg(2'd3, 1'b1, 1'b1, 32'h04C11DB7, 32'hFFFFFFFF, 32'hFFFFFFFF);
            init_crc;
            wait_idle;
            bc_a = 0; bc_b = 0; bc_c = 0; bc_d = 0;
            apb_write(R_DATA, 32'h0403_0201, 4'hF);
            wait_idle;
            wait_clk(2);
            case (ti)
                0: check("A busy clocks", bc_a, 4);
                1: check("B busy clocks", bc_b, 32);
                2: check("C busy clocks", bc_c, 8);
                default: check("D busy clocks", bc_d, 16);
            endcase
        end

        //======================================================================
        begin_test(11, "DATA read = RESULT read");
        tgt = 0;
        set_check_msg;
        prog_cfg(2'd3, 1'b1, 1'b1, 32'h04C11DB7, 32'hFFFFFFFF, 32'hFFFFFFFF);
        init_crc; feed(1); wait_idle;
        apb_read(R_RES);   r1 = rd;
        apb_read(R_DATA);
        check("DATA read equals RESULT", rd, r1);
        check("and is the CRC-32 check value", r1, 32'hCBF43926);

        //======================================================================
        begin_test(12, "sticky flags clear independently");
        tgt = 1;                                     // UNROLL 1, queue of 2: easy to overflow
        prog_cfg(2'd3, 1'b1, 1'b1, 32'h04C11DB7, 32'hFFFFFFFF, 32'hFFFFFFFF);
        init_crc;
        for (i = 0; i < 6; i = i + 1)                // no flow control: OVR
            apb_write(R_DATA, 32'h0403_0201, 4'hF);
        apb_write(R_POLY, 32'h1234_5678, 4'hF);      // busy: CFGERR
        apb_write(R_DATA, 32'h1111_1111, 4'b0010);   // unsupported strobe: BADSTRB
        apb_read(R_STATUS);
        check("all three flags set", rd[10:8], 3'b111);
        apb_write(R_STATUS, 32'h0000_0000, 4'hF);    // writing zeros clears nothing
        apb_read(R_STATUS);
        check("write of 0 clears nothing", rd[10:8], 3'b111);
        apb_write(R_STATUS, 32'h0000_0700, 4'b0001); // flags live in byte 1: not strobed
        apb_read(R_STATUS);
        check("W1C without PSTRB[1] clears nothing", rd[10:8], 3'b111);
        apb_write(R_STATUS, 32'h0000_0100, 4'hF);    // OVR only
        apb_read(R_STATUS);
        check("OVR cleared alone", rd[10:8], 3'b110);
        apb_write(R_STATUS, 32'h0000_0200, 4'hF);    // CFGERR only
        apb_read(R_STATUS);
        check("CFGERR cleared alone", rd[10:8], 3'b100);
        apb_write(R_STATUS, 32'h0000_0400, 4'hF);    // BADSTRB only
        apb_read(R_STATUS);
        check("BADSTRB cleared alone", rd[10:8], 3'b000);
        wait_idle;
        // the same again, cleared in the reverse order
        init_crc;
        for (i = 0; i < 6; i = i + 1)
            apb_write(R_DATA, 32'h0403_0201, 4'hF);
        apb_write(R_POLY, 32'h1234_5678, 4'hF);
        apb_write(R_DATA, 32'h1111_1111, 4'b0010);
        apb_read(R_STATUS);
        check("all three flags set again", rd[10:8], 3'b111);
        apb_write(R_STATUS, 32'h0000_0400, 4'hF);
        apb_read(R_STATUS);
        check("BADSTRB cleared first", rd[10:8], 3'b011);
        apb_write(R_STATUS, 32'h0000_0200, 4'hF);
        apb_read(R_STATUS);
        check("CFGERR cleared second", rd[10:8], 3'b001);
        apb_write(R_STATUS, 32'h0000_0100, 4'hF);
        apb_read(R_STATUS);
        check("OVR cleared last", rd[10:8], 3'b000);
        wait_idle;

        //======================================================================
        begin_test(13, "CTRL write without PSTRB[0] must not issue INIT");
        tgt = 0;
        set_check_msg;
        prog_cfg(2'd3, 1'b1, 1'b1, 32'h04C11DB7, 32'hFFFFFFFF, 32'hFFFFFFFF);
        init_crc; feed(1); wait_idle;
        rdchk(R_RES, 32'hCBF43926, "result before the CTRL writes");
        apb_write(R_CTRL, 32'hFFFF_FFFF, 4'b1110);   // bit 0 = 1 but byte 0 not strobed
        wait_idle;
        rdchk(R_RES, 32'hCBF43926, "no INIT without PSTRB[0]");
        apb_write(R_CTRL, 32'hFFFF_FFFE, 4'hF);      // byte 0 strobed but bit 0 = 0
        wait_idle;
        rdchk(R_RES, 32'hCBF43926, "no INIT with bit 0 = 0");
        apb_write(R_CTRL, 32'h0000_0001, 4'b0001);   // the minimal valid INIT
        wait_idle;
        rdchk(R_RES, 32'h0000_0000, "INIT with PSTRB = 0001 is applied");

        //======================================================================
        begin_test(14, "nexa_crc_slot on a 32-slot bus");
        sl_xfer(SL_SLOT, 1'b0, R_ID, 32'd0, 4'hF);
        check("ID through the slot",            sl_rd, 32'h4352_2001);
        check("no PSLVERR on a valid read",     sl_err, 0);
        check("PREADY silent outside the slot", sl_x_rdy, 0);
        check("PSLVERR silent outside the slot", sl_x_err, 0);
        check("PRDATA zero outside the slot",   sl_x_dat, 0);
        sl_xfer(SL_SLOT, 1'b0, R_CAP, 32'd0, 4'hF);
        check("CAP through the slot (FIFO_AW 1, UNROLL 4)", sl_rd, 32'h0000_0401);
        sl_xfer(SL_SLOT - 1, 1'b1, R_POLY, 32'h1234_5678, 4'hF);   // a neighbour slot
        sl_xfer(SL_SLOT + 1, 1'b1, R_POLY, 32'h1234_5678, 4'hF);
        sl_xfer(SL_SLOT, 1'b0, R_POLY, 32'd0, 4'hF);
        check("POLY not written through slots 19 / 21", sl_rd, 32'h04C1_1DB7);
        sl_xfer(SL_SLOT, 1'b0, 12'h100, 32'd0, 4'hF);
        check("unmapped offset -> PSLVERR at the slot", sl_err, 1);
        check("PSLVERR still silent outside the slot", sl_x_err, 0);
        // end to end: CRC-32 of "123456789" through the slot
        sl_xfer(SL_SLOT, 1'b1, R_CTRL, 32'h1, 4'hF);
        sl_wait_room; sl_xfer(SL_SLOT, 1'b1, R_DATA, 32'h3433_3231, 4'hF);
        sl_wait_room; sl_xfer(SL_SLOT, 1'b1, R_DATA, 32'h3837_3635, 4'hF);
        sl_wait_room; sl_xfer(SL_SLOT, 1'b1, R_DATA, 32'h0000_0039, 4'h1);
        sl_wait_idle;
        sl_xfer(SL_SLOT, 1'b0, R_RES, 32'd0, 4'hF);
        check("CRC-32 of 123456789 through the slot", sl_rd, 32'hCBF43926);

        //======================================================================
        wait_clk(5);
        check("A assertions", dut_a.chk_err + dut_a.u_eng.chk_err, 0);
        check("B assertions", dut_b.chk_err + dut_b.u_eng.chk_err, 0);
        check("C assertions", dut_c.chk_err + dut_c.u_eng.chk_err, 0);
        check("D assertions", dut_d.chk_err + dut_d.u_eng.chk_err, 0);
        check("E assertions", dut_e.u_crc.chk_err + dut_e.u_crc.u_eng.chk_err, 0);
        $display("");
        $display("======================================");
        if (err_cnt == 0)
            $display("  TB RESULT: PASS (%0d checks)", chk_cnt);
        else
            $display("  TB RESULT: FAIL (%0d errors / %0d checks)", err_cnt, chk_cnt);
        $display("======================================");
        $finish;
    end

    initial begin
        #400_000_000;
        $display("TB RESULT: FAIL (global timeout)");
        $finish;
    end

endmodule