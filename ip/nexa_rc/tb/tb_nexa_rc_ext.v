//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_rc_ext.v
//  Module      : tb_nexa_rc_ext  (+ helper module rc_bench)
//  Description : Extended testbench for nexa_apb_rc. Complements tb_nexa_rc.v.
//                Seven independent benches run in parallel, each with its own
//                clock, DUT and APB master (rc_bench, selected by TEST):
//                  0  compact preset, SBUS + PPM, 8 ch:
//                     RD16=1 TH_W=8 SYNC_REG=0 CH_W=11 PPM_SHIFT=1
//                     (capability regs, 16-bit reads, byte strobes, coarse arm /
//                      throttle thresholds at their exact boundary, SBUS, PPM)
//                  1  default config at 100 MHz   (bit divider, us / ms ticks)
//                  2  default config at 27 MHz    (clock that is not a multiple of
//                     the bit rate in MHz, US_DIV = 27)
//                  3  default config, SBUS transmitter 3 % slow
//                  4  default config, SBUS transmitter 3 % fast
//                  5  NCH = 1, CNT_W = 4, AGE_W = 6: FRAMES / ERRORS / AGE
//                     saturation, 17 back-to-back frames, full-scale channel
//                     values 0 and 2047, non-existent channel
//                  6  NCH = 16: all 22 SBUS data bytes, 16 PPM channels, SBUS
//                     extremes (0, 2047), PPM 250 us and 2990 us intervals
//                Every bench also checks AGE_MS about 20 ms after a frame (ms tick
//                accuracy at its clock).
//                Prints "TB RESULT: PASS (n checks)" or "TB RESULT: FAIL (...)".
//  Run         : sim/run_sim_ext.do (Questa) or sim/run_sim.sh ext | ext-iverilog.
//                About 175 ms of simulated time, seven DUTs: allow a few minutes.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module rc_bench #(
    parameter TEST      = 1,
    parameter HALF_PS   = 10000,         // half clock period in ps
    parameter CLK_HZ    = 50000000,
    parameter NCH       = 8,
    parameter CH_W      = 12,
    parameter AGE_W     = 10,
    parameter CNT_W     = 8,
    parameter SBUS_EN   = 1,
    parameter PPM_EN    = 1,
    parameter HAS_DIAG  = 1,
    parameter HAS_SW    = 1,
    parameter TH_W      = 16,
    parameter PPM_SHIFT = 0,
    parameter SYNC_REG  = 1,
    parameter RD16      = 0,
    parameter TOUT_RST  = 100,
    parameter BP_NS     = 10000,         // SBUS bit period of the transmitter (ns)
    parameter [255:0] NAME = "bench"
) (
    output reg        done,
    output reg [31:0] nerr_o,
    output reg [31:0] nchk_o
);

    //--------------------------------------------------------------------------
    // clock, DUT, APB master
    //--------------------------------------------------------------------------
    reg         clk   = 1'b0;
    reg         rst_n = 1'b0;
    always #(HALF_PS / 1000.0) clk = ~clk;

    reg         psel = 1'b0, penable = 1'b0, pwrite = 1'b0;
    reg  [11:0] paddr = 12'd0;
    reg  [31:0] pwdata = 32'd0;
    reg  [3:0]  pstrb = 4'hF;
    wire [31:0] prdata;
    wire        pready, pslverr;
    reg         rc_in = 1'b0;
    wire        rc_valid, rc_fs, rc_frame, rc_arm, rc_thr;
    wire [NCH*CH_W-1:0] rc_data;

    nexa_apb_rc #(.CLK_HZ(CLK_HZ), .NCH(NCH), .CH_W(CH_W), .AGE_W(AGE_W), .CNT_W(CNT_W),
                  .SBUS_EN(SBUS_EN), .PPM_EN(PPM_EN), .HAS_DIAG(HAS_DIAG), .HAS_SW(HAS_SW),
                  .TH_W(TH_W), .PPM_SHIFT(PPM_SHIFT), .SYNC_REG(SYNC_REG), .RD16(RD16),
                  .TOUT_RST(TOUT_RST)) dut (
        .clk(clk), .rst_n(rst_n),
        .psel(psel), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb), .prdata(prdata), .pready(pready), .pslverr(pslverr),
        .rc_in_i(rc_in), .tick_ms_i(1'b0),
        .rc_valid_o(rc_valid), .rc_failsafe_o(rc_fs), .rc_frame_o(rc_frame),
        .rc_arm_o(rc_arm), .rc_thr_low_o(rc_thr), .rc_data_o(rc_data)
    );

    integer nchk = 0, nerr = 0, nfr = 0;
    reg [31:0] rd;
    reg        er;

    always @(posedge clk) if (rc_frame) nfr = nfr + 1;

    task chk(input [511:0] name, input [31:0] got, input [31:0] exp);
        begin
            nchk = nchk + 1;
            if (got !== exp) begin
                nerr = nerr + 1;
                $display("FAIL [%0s]: %0s got=0x%08h exp=0x%08h t=%0t", NAME, name, got, exp, $time);
            end
        end
    endtask

    task chk_near(input [511:0] name, input [31:0] got, input [31:0] exp);
        begin
            nchk = nchk + 1;
            if (got + 1 < exp || got > exp + 1) begin
                nerr = nerr + 1;
                $display("FAIL [%0s]: %0s got=%0d exp=%0d (+-1) t=%0t", NAME, name, got, exp, $time);
            end
        end
    endtask

    task apb_wrs(input [11:0] a, input [31:0] d, input [3:0] s);
        begin
            @(negedge clk);
            psel = 1; penable = 0; pwrite = 1; paddr = a; pwdata = d; pstrb = s;
            @(negedge clk);
            penable = 1;
            #1 er = pslverr;
            @(negedge clk);
            psel = 0; penable = 0; pwrite = 0; pstrb = 4'hF;
        end
    endtask

    task apb_wr(input [11:0] a, input [31:0] d);
        begin apb_wrs(a, d, 4'hF); end
    endtask

    task apb_rd(input [11:0] a);
        begin
            @(negedge clk);
            psel = 1; penable = 0; pwrite = 0; paddr = a;
            @(negedge clk);
            penable = 1;
            #1 rd = prdata;
            er = pslverr;
            @(negedge clk);
            psel = 0; penable = 0;
            if (RD16 != 0) begin                       // RD16 = 1: every read fits 16 bit
                nchk = nchk + 1;
                if (rd[31:16] !== 16'd0) begin
                    nerr = nerr + 1;
                    $display("FAIL [%0s]: RD16 read of 0x%03h has bits above 15: 0x%08h", NAME, a, rd);
                end
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // SBUS transmitter (8E2, inverted line, bit period BP_NS)
    //--------------------------------------------------------------------------
    reg [10:0] chv [0:15];

    task sb_pin(input b);
        begin rc_in = ~b; #(BP_NS); end
    endtask

    task sb_byte(input [7:0] d, input badp);
        integer n;
        begin
            sb_pin(1'b0);
            for (n = 0; n < 8; n = n + 1) sb_pin(d[n]);
            sb_pin((^d) ^ badp);
            sb_pin(1'b1);
            sb_pin(1'b1);
        end
    endtask

    // badpar: data byte index with wrong parity (-1 none); badend: wrong end byte;
    // gapns: silence after the frame (0 = the next frame follows immediately)
    task sb_frame(input [3:0] flags, input integer badpar, input integer badend, input integer gapns);
        reg [175:0] bits;
        integer n;
        begin
            for (n = 0; n < 16; n = n + 1) bits[n*11 +: 11] = chv[n];
            sb_byte(8'h0F, 1'b0);
            for (n = 0; n < 22; n = n + 1) sb_byte(bits[n*8 +: 8], (n == badpar));
            sb_byte({4'd0, flags}, 1'b0);
            sb_byte(badend ? 8'h01 : 8'h00, 1'b0);
            rc_in = 1'b0;
            if (gapns > 0) #(gapns);
        end
    endtask

    //--------------------------------------------------------------------------
    // PPM transmitter
    //--------------------------------------------------------------------------
    integer ppw [0:15];

    task pp_pulse(input integer hi_us);
        begin rc_in = 1'b1; #(hi_us * 1000); rc_in = 1'b0; end
    endtask

    task pp_frame(input integer nsend, input integer gapus);
        integer n, hi;
        begin
            for (n = 0; n < nsend; n = n + 1) begin
                hi = ppw[n] / 3;
                pp_pulse(hi);
                #((ppw[n] - hi) * 1000);
            end
            pp_pulse(100);
            #((gapus - 100) * 1000);
        end
    endtask

    //--------------------------------------------------------------------------
    // register offsets
    //--------------------------------------------------------------------------
    localparam [11:0] R_CTRL = 12'h000, R_STAT = 12'h004, R_FRM = 12'h008, R_ERR = 12'h00C,
                      R_AGE  = 12'h010, R_TOUT = 12'h014, R_BAUD = 12'h018, R_SYNC = 12'h01C,
                      R_SWC  = 12'h020, R_ATH  = 12'h024, R_TTH  = 12'h028, R_CH0  = 12'h040,
                      R_CAP  = 12'hF00, R_CAP2 = 12'hF04, R_VER  = 12'hF08, R_ID   = 12'hF0C,
                      R_CAP3 = 12'hF10;

    //--------------------------------------------------------------------------
    // common sequences
    //--------------------------------------------------------------------------
    task basic_sbus;
        integer n;
        begin
            apb_wr(R_CTRL, 32'h5);                       // EN | INV, SBUS
            #200000;
            sb_frame(4'h0, -1, 0, 4000000);              // good frame
            #100000;
            apb_rd(R_FRM);  chk("SBUS FRAMES = 1", rd, 32'd1);
            apb_rd(R_ERR);  chk("SBUS ERRORS = 0", rd, 32'd0);
            for (n = 0; n < NCH; n = n + 1) begin
                apb_rd(R_CH0 + 4*n);
                chk("SBUS channel", rd, chv[n]);
            end
            chk("rc_data_o last channel", rc_data[(NCH-1)*CH_W +: CH_W], chv[NCH-1]);
            apb_rd(R_STAT);
            chk("SBUS fresh", rd[0], 1'b1);
            chk("SBUS no failsafe", rd[1], 1'b0);

            if (TEST == 0) begin                         // coarse thresholds, exact boundary
                // ch1 = 992 -> 992 >> 3 = 124 ; ch0 = 172 -> 21 (TW = 8, CH_W = 11)
                chk("D arm at the threshold (124 >= 124)", rd[7], 1'b1);
                chk("D thr_low (21 < 22)", rd[8], 1'b1);
                chk("D rc_arm_o", rc_arm, 1'b1);
                chk("D rc_thr_low_o", rc_thr, 1'b1);
                apb_wr(R_ATH, 32'd125);                  // one above: arm drops
                apb_wr(R_TTH, 32'd21);                   // equal: throttle no longer low
                #2000;
                apb_rd(R_STAT);
                chk("D arm just below the threshold", rd[7], 1'b0);
                chk("D thr_low at the threshold", rd[8], 1'b0);
            end

            sb_frame(4'h0, 5, 0, 4000000);               // parity error
            apb_rd(R_ERR);  chk("SBUS ERRORS = 1", rd, 32'd1);
            sb_frame(4'h0, -1, 0, 4000000);              // good again
            #100000;
            apb_rd(R_FRM);  chk("SBUS FRAMES = 2", rd, 32'd2);
            chk("SBUS frame pulses", nfr, 2);

            #15900000;                                   // about 20 ms after the last commit
            apb_rd(R_AGE);  chk_near("AGE_MS about 20 ms", rd, 32'd20);
            apb_wr(R_CTRL, 32'h4);                       // EN = 0
        end
    endtask

    task basic_ppm;
        integer n;
        begin
            apb_wr(R_CTRL, 32'hF);                       // EN | MODE | INV | CLR
            #4000000;
            pp_frame(NCH, 3500);
            pp_frame(NCH, 3500);
            pp_frame(NCH, 3500);
            pp_frame(NCH, 3500);
            apb_rd(R_FRM);  chk("PPM FRAMES = 3", rd, 32'd3);
            apb_rd(R_ERR);  chk("PPM ERRORS = 0", rd, 32'd0);
            for (n = 0; n < NCH; n = n + 1) begin
                apb_rd(R_CH0 + 4*n);
                chk_near("PPM channel", rd, ppw[n] >> PPM_SHIFT);
            end
            apb_wr(R_CTRL, 32'h6);                       // EN = 0
        end
    endtask

    //--------------------------------------------------------------------------
    // per-bench sequences
    //--------------------------------------------------------------------------
    integer n;

    initial begin
        done = 1'b0; nerr_o = 32'd0; nchk_o = 32'd0;

        chv[0] = 11'd172;  chv[1] = 11'd992;  chv[2] = 11'd1811; chv[3] = 11'd1000;
        chv[4] = 11'd1500; chv[5] = 11'd200;  chv[6] = 11'd1700; chv[7] = 11'd666;
        for (n = 8; n < 16; n = n + 1) chv[n] = 11'd992;
        ppw[0] = 600;  ppw[1] = 750;  ppw[2] = 900;  ppw[3] = 1400;
        ppw[4] = 800;  ppw[5] = 1300; ppw[6] = 1000; ppw[7] = 1200;
        for (n = 8; n < 16; n = n + 1) ppw[n] = 1000;

        #200 rst_n = 1'b1;
        #400;

        //======================================================================
        if (TEST == 0) begin
        //======================================================================
            // compact preset: capability registers
            apb_rd(R_CAP);   chk("D CAP (no ID in the high half)", rd, 32'h0000_0B08);
            apb_rd(R_CAP2);  chk("D CAP2", rd, 32'h0000_080A);
            apb_rd(R_VER);   chk("D VERSION", rd, 32'h0000_0100);
            apb_rd(R_ID);    chk("D ID", rd, 32'h0000_5243);
            apb_rd(R_CAP3);  chk("D CAP3", rd, 32'h0000_428F);
            apb_rd(R_SYNC);  chk("D SYNC fixed 2**11 us", rd, 32'd2048);
            apb_wr(R_SYNC, 32'd1234);
            chk("D SYNC write no error", er, 1'b0);
            apb_rd(R_SYNC);  chk("D SYNC write ignored", rd, 32'd2048);

            // byte strobes on a RW register (TIMEOUT, reset 100 = 0x64)
            apb_rd(R_TOUT);  chk("D TIMEOUT reset", rd, 32'd100);
            apb_wrs(R_TOUT, 32'h0000_0200, 4'b0010);     // only byte 1
            apb_rd(R_TOUT);  chk("D strobe byte 1", rd, 32'h0264);
            apb_wrs(R_TOUT, 32'h0000_00FF, 4'b0001);     // only byte 0
            apb_rd(R_TOUT);  chk("D strobe byte 0", rd, 32'h02FF);
            apb_wrs(R_TOUT, 32'h0000_0000, 4'b0000);     // no strobe: no change
            apb_rd(R_TOUT);  chk("D no strobe, no change", rd, 32'h02FF);
            apb_wr(R_TOUT, 32'd100);
            apb_rd(R_TOUT);  chk("D TIMEOUT restored", rd, 32'd100);

            // two APB accesses with no idle cycle in between are covered by apb_rd / apb_wr
            // (each starts right after the previous finishes)
            apb_wr(R_SWC, 32'h0000_0001);                // ARM_CH = 1, THR_CH = 0
            apb_wr(R_ATH, 32'd124);                      // (992 >> 3)
            apb_wr(R_TTH, 32'd22);                       // (172 >> 3 = 21) < 22
            basic_sbus;
            basic_ppm;

        //======================================================================
        end else if (TEST == 1 || TEST == 2 || TEST == 3 || TEST == 4) begin
        //======================================================================
            basic_sbus;
            basic_ppm;

        //======================================================================
        end else if (TEST == 5) begin
        //======================================================================
            apb_rd(R_CAP);   chk("E CAP", rd, 32'h5243_0B01);
            apb_rd(R_CAP2);  chk("E CAP2", rd, 32'h000D_0406);
            apb_rd(R_CAP3);  chk("E CAP3", rd, 32'h0000_590D);
            apb_rd(R_TOUT);  chk("E TIMEOUT reset", rd, 32'd40);
            apb_rd(R_CH0 + 12'd4);
            chk("E channel 1 does not exist", er, 1'b1);

            apb_wr(R_CTRL, 32'h5);
            #200000;

            chv[0] = 11'd2047;                           // full scale
            for (n = 0; n < 16; n = n + 1) sb_frame(4'h0, -1, 0, 0);   // back to back
            #100000;
            apb_rd(R_CH0);   chk("E ch0 = 2047", rd, 32'd2047);
            apb_rd(R_FRM);   chk("E FRAMES saturated at 15", rd, 32'd15);

            chv[0] = 11'd0;                              // zero
            sb_frame(4'h0, -1, 0, 0);                    // the 17th good frame
            #100000;
            apb_rd(R_CH0);   chk("E ch0 = 0", rd, 32'd0);
            apb_rd(R_FRM);   chk("E FRAMES stays 15", rd, 32'd15);
            chk("E frame pulses = 17", nfr, 17);
            apb_rd(R_ERR);   chk("E ERRORS = 0", rd, 32'd0);

            for (n = 0; n < 17; n = n + 1) sb_frame(4'h0, -1, 1, 0);   // wrong end byte
            #100000;
            apb_rd(R_ERR);   chk("E ERRORS saturated at 15", rd, 32'd15);
            apb_rd(R_FRM);   chk("E FRAMES unchanged by bad frames", rd, 32'd15);
            chk("E no extra frame pulses", nfr, 17);
            apb_rd(R_STAT);  chk("E ERRSEEN set", rd[6], 1'b1);

            #70000000;                                   // 70 ms of silence > 63 ms
            apb_rd(R_AGE);   chk("E AGE saturated at 2**6 - 1", rd, 32'd63);
            apb_rd(R_STAT);
            chk("E link lost: not fresh", rd[0], 1'b0);
            chk("E link lost: failsafe", rd[1], 1'b1);

            apb_wr(R_CTRL, 32'hD);                       // EN | INV | CLR
            apb_rd(R_FRM);   chk("E CLR FRAMES", rd, 32'd0);
            apb_rd(R_ERR);   chk("E CLR ERRORS", rd, 32'd0);

        //======================================================================
        end else if (TEST == 6) begin
        //======================================================================
            apb_rd(R_CAP);   chk("F CAP", rd, 32'h5243_0C10);

            chv[0]  = 11'd0;    chv[1]  = 11'd2047; chv[2]  = 11'd1;    chv[3]  = 11'd2046;
            chv[4]  = 11'd1024; chv[5]  = 11'd1023; chv[6]  = 11'd555;  chv[7]  = 11'd1500;
            chv[8]  = 11'd100;  chv[9]  = 11'd1900; chv[10] = 11'd7;    chv[11] = 11'd2040;
            chv[12] = 11'd992;  chv[13] = 11'd172;  chv[14] = 11'd1811; chv[15] = 11'd1234;
            ppw[0]  = 600;  ppw[1]  = 750;  ppw[2]  = 900;  ppw[3]  = 1400;
            ppw[4]  = 800;  ppw[5]  = 1300; ppw[6]  = 1000; ppw[7]  = 1200;
            ppw[8]  = 250;  ppw[9]  = 2990; ppw[10] = 500;  ppw[11] = 1100;
            ppw[12] = 1700; ppw[13] = 2000; ppw[14] = 400;  ppw[15] = 650;

            basic_sbus;
            basic_ppm;
        end

        nerr_o = nerr;
        nchk_o = nchk;
        done   = 1'b1;
    end

endmodule


module tb_nexa_rc_ext;

    wire d0, d1, d2, d3, d4, d5, d6;
    wire [31:0] e0, e1, e2, e3, e4, e5, e6;
    wire [31:0] c0, c1, c2, c3, c4, c5, c6;

    // 0: compact preset at 50 MHz
    rc_bench #(.TEST(0), .NAME("compact"),
               .CH_W(11), .PPM_SHIFT(1), .TH_W(8), .SYNC_REG(0), .RD16(1))
        b0 (.done(d0), .nerr_o(e0), .nchk_o(c0));

    // 1: 100 MHz
    rc_bench #(.TEST(1), .NAME("100MHz"), .HALF_PS(5000), .CLK_HZ(100000000))
        b1 (.done(d1), .nerr_o(e1), .nchk_o(c1));

    // 2: 27 MHz
    rc_bench #(.TEST(2), .NAME("27MHz"), .HALF_PS(18519), .CLK_HZ(27000000))
        b2 (.done(d2), .nerr_o(e2), .nchk_o(c2));

    // 3, 4: SBUS transmitter 3 % slow / fast
    rc_bench #(.TEST(3), .NAME("baud+3%"), .BP_NS(10300))
        b3 (.done(d3), .nerr_o(e3), .nchk_o(c3));
    rc_bench #(.TEST(4), .NAME("baud-3%"), .BP_NS(9700))
        b4 (.done(d4), .nerr_o(e4), .nchk_o(c4));

    // 5: one channel, small counters, SBUS only
    rc_bench #(.TEST(5), .NAME("NCH=1"), .NCH(1), .CH_W(11), .AGE_W(6), .CNT_W(4),
               .PPM_EN(0), .TOUT_RST(40))
        b5 (.done(d5), .nerr_o(e5), .nchk_o(c5));

    // 6: sixteen channels
    rc_bench #(.TEST(6), .NAME("NCH=16"), .NCH(16))
        b6 (.done(d6), .nerr_o(e6), .nchk_o(c6));

    initial begin
        wait (d0 & d1 & d2 & d3 & d4 & d5 & d6);
        #1000;
        if ((e0 + e1 + e2 + e3 + e4 + e5 + e6) == 0)
            $display("TB RESULT: PASS (%0d checks)", c0 + c1 + c2 + c3 + c4 + c5 + c6);
        else
            $display("TB RESULT: FAIL (%0d errors / %0d checks)",
                     e0 + e1 + e2 + e3 + e4 + e5 + e6, c0 + c1 + c2 + c3 + c4 + c5 + c6);
        $finish;
    end

    initial begin
        #500000000;
        $display("TB RESULT: FAIL (watchdog: done = %b%b%b%b%b%b%b)", d6, d5, d4, d3, d2, d1, d0);
        $finish;
    end

endmodule
