//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_rc.v
//  Module      : tb_nexa_rc
//  Description : Self-checking testbench for nexa_apb_rc. Three configurations
//                run on one APB master and one 50 MHz clock:
//                  A  default: SBUS + PPM, 8 channels, diagnostics, arm/thr decode
//                  B  lean SBUS: 4 channels, 11 bit, no diag, no decode,
//                     BAUD_REG = 1 (run at 200 kbaud), MS_EXT = 1, APB_LIGHT = 1
//                  C  PPM only: 6 channels, 3 sync stages, arm decode,
//                     normal and inverted PPM waveform
//                Prints "TB RESULT: PASS (n checks)" or "TB RESULT: FAIL (...)".
//  Run         : see sim/run_sim.sh (Icarus) or sim/run_sim.do (Questa).
//                About 300 ms of simulated time.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_rc;

    //--------------------------------------------------------------------------
    // clock, reset, APB master
    //--------------------------------------------------------------------------
    reg         clk   = 1'b0;
    reg         rst_n = 1'b0;
    always #10 clk = ~clk;                                   // 50 MHz

    reg  [2:0]  psel_v  = 3'b000;
    reg         penable = 1'b0;
    reg         pwrite  = 1'b0;
    reg  [11:0] paddr   = 12'd0;
    reg  [31:0] pwdata  = 32'd0;
    reg  [3:0]  pstrb   = 4'hF;

    wire [31:0] prdata_a, prdata_b, prdata_c;
    wire        pready_a, pready_b, pready_c;
    wire        pslverr_a, pslverr_b, pslverr_c;

    reg  [2:0]  rcp = 3'b000;                                // RC pins A, B, C
    reg         tick_ms_b = 1'b0;

    wire        a_valid, a_fs, a_frame, a_arm, a_thr;
    wire [8*12-1:0] a_data;
    wire        b_valid, b_fs, b_frame, b_arm, b_thr;
    wire [4*11-1:0] b_data;
    wire        c_valid, c_fs, c_frame, c_arm, c_thr;
    wire [6*11-1:0] c_data;

    nexa_apb_rc #(.CLK_HZ(50000000)) dut_a (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_v[0]), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb), .prdata(prdata_a), .pready(pready_a), .pslverr(pslverr_a),
        .rc_in_i(rcp[0]), .tick_ms_i(1'b0),
        .rc_valid_o(a_valid), .rc_failsafe_o(a_fs), .rc_frame_o(a_frame),
        .rc_arm_o(a_arm), .rc_thr_low_o(a_thr), .rc_data_o(a_data)
    );

    nexa_apb_rc #(.CLK_HZ(50000000), .NCH(4), .CH_W(11), .AGE_W(8), .CNT_W(4),
                  .SBUS_EN(1), .PPM_EN(0), .HAS_DIAG(0), .HAS_SW(0),
                  .BAUD_REG(1), .MS_EXT(1), .APB_LIGHT(1)) dut_b (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_v[1]), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb), .prdata(prdata_b), .pready(pready_b), .pslverr(pslverr_b),
        .rc_in_i(rcp[1]), .tick_ms_i(tick_ms_b),
        .rc_valid_o(b_valid), .rc_failsafe_o(b_fs), .rc_frame_o(b_frame),
        .rc_arm_o(b_arm), .rc_thr_low_o(b_thr), .rc_data_o(b_data)
    );

    nexa_apb_rc #(.CLK_HZ(50000000), .NCH(6), .CH_W(11), .SBUS_EN(0), .PPM_EN(1), .SYNC_STAGES(3),
                  .PPM_SHIFT(1), .TH_W(8), .SYNC_REG(0), .RD16(1)) dut_c (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_v[2]), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb), .prdata(prdata_c), .pready(pready_c), .pslverr(pslverr_c),
        .rc_in_i(rcp[2]), .tick_ms_i(1'b0),
        .rc_valid_o(c_valid), .rc_failsafe_o(c_fs), .rc_frame_o(c_frame),
        .rc_arm_o(c_arm), .rc_thr_low_o(c_thr), .rc_data_o(c_data)
    );

    // 1 ms pulse for dut_b (MS_EXT = 1)
    reg [15:0] msd = 16'd0;
    always @(posedge clk) begin
        tick_ms_b <= (msd == 16'd0);
        msd       <= (msd == 16'd49999) ? 16'd0 : (msd + 16'd1);
    end

    // frame pulse counters
    integer a_frames = 0, b_frames = 0, c_frames = 0;
    always @(posedge clk) begin
        if (a_frame) a_frames = a_frames + 1;
        if (b_frame) b_frames = b_frames + 1;
        if (c_frame) c_frames = c_frames + 1;
    end

    //--------------------------------------------------------------------------
    // checking helpers
    //--------------------------------------------------------------------------
    integer nchk = 0, nerr = 0;
    reg [31:0] rd;
    reg        er;

    task chk(input [511:0] name, input [31:0] got, input [31:0] exp);
        begin
            nchk = nchk + 1;
            if (got !== exp) begin
                nerr = nerr + 1;
                $display("FAIL: %0s got=0x%08h exp=0x%08h t=%0t", name, got, exp, $time);
            end
        end
    endtask

    task chk_near(input [511:0] name, input [31:0] got, input [31:0] exp);
        begin
            nchk = nchk + 1;
            if (got + 1 < exp || got > exp + 1) begin
                nerr = nerr + 1;
                $display("FAIL: %0s got=%0d exp=%0d (+-1) t=%0t", name, got, exp, $time);
            end
        end
    endtask

    task apb_wr(input integer t, input [11:0] a, input [31:0] d);
        begin
            @(negedge clk);
            psel_v = 3'b000; psel_v[t] = 1'b1; penable = 1'b0; pwrite = 1'b1;
            paddr = a; pwdata = d; pstrb = 4'hF;
            @(negedge clk);
            penable = 1'b1;
            #1 er = (t == 0) ? pslverr_a : (t == 1) ? pslverr_b : pslverr_c;
            @(negedge clk);
            psel_v = 3'b000; penable = 1'b0; pwrite = 1'b0;
        end
    endtask

    task apb_rd(input integer t, input [11:0] a);
        begin
            @(negedge clk);
            psel_v = 3'b000; psel_v[t] = 1'b1; penable = 1'b0; pwrite = 1'b0; paddr = a;
            @(negedge clk);
            penable = 1'b1;
            #1 rd = (t == 0) ? prdata_a : (t == 1) ? prdata_b : prdata_c;
            er = (t == 0) ? pslverr_a : (t == 1) ? pslverr_b : pslverr_c;
            @(negedge clk);
            psel_v = 3'b000; penable = 1'b0;
        end
    endtask

    //--------------------------------------------------------------------------
    // SBUS transmitter (8E2, inverted line, bit period bp ns)
    //--------------------------------------------------------------------------
    integer bp = 10000;
    reg [10:0] chv [0:15];

    task sb_pin(input integer w, input b);
        begin rcp[w] = ~b; #(bp); end
    endtask

    task sb_byte(input integer w, input [7:0] d, input badp);
        integer n;
        begin
            sb_pin(w, 1'b0);                                  // start
            for (n = 0; n < 8; n = n + 1) sb_pin(w, d[n]);
            sb_pin(w, (^d) ^ badp);                           // even parity
            sb_pin(w, 1'b1);                                  // stop 1
            sb_pin(w, 1'b1);                                  // stop 2
        end
    endtask

    // badpar: index of the data byte with a wrong parity (-1 = none)
    task sb_frame(input integer w, input [3:0] flags, input integer badpar,
                  input integer badhdr, input integer badend);
        reg [175:0] bits;
        integer n;
        begin
            for (n = 0; n < 16; n = n + 1) bits[n*11 +: 11] = chv[n];
            sb_byte(w, badhdr ? 8'h0E : 8'h0F, 1'b0);
            for (n = 0; n < 22; n = n + 1) sb_byte(w, bits[n*8 +: 8], (n == badpar));
            sb_byte(w, {4'd0, flags}, 1'b0);
            sb_byte(w, badend ? 8'h01 : 8'h00, 1'b0);
            rcp[w] = 1'b0;
            #4000000;                                         // 4 ms silence
        end
    endtask

    // header + (n-1) data bytes, then silence: a truncated frame
    task sb_partial(input integer w, input integer n);
        reg [175:0] bits;
        integer k;
        begin
            for (k = 0; k < 16; k = k + 1) bits[k*11 +: 11] = chv[k];
            sb_byte(w, 8'h0F, 1'b0);
            for (k = 0; k < n - 1; k = k + 1) sb_byte(w, bits[k*8 +: 8], 1'b0);
            rcp[w] = 1'b0;
            #4000000;
        end
    endtask

    //--------------------------------------------------------------------------
    // PPM transmitter (interval between equal edges = channel value)
    //--------------------------------------------------------------------------
    integer ppw [0:7];
    reg     pinv = 1'b0;                                      // 1 = inverted waveform

    task pp_pin(input integer w, input v);
        begin rcp[w] = v ^ pinv; end
    endtask

    task pp_pulse(input integer w);
        begin pp_pin(w, 1'b1); #300000; pp_pin(w, 1'b0); end
    endtask

    task pp_pulse_notch(input integer w);                    // second edge only 100 us after the first
        begin
            pp_pin(w, 1'b1); #50000;
            pp_pin(w, 1'b0); #50000;
            pp_pin(w, 1'b1); #200000;
            pp_pin(w, 1'b0);
        end
    endtask

    // nsend channels, notch in channel gl (-1 = none), then the closing pulse,
    // gapus = time from the closing pulse's edge to the next frame's first edge
    task pp_frame(input integer w, input integer gl, input integer nsend, input integer gapus);
        integer n;
        begin
            for (n = 0; n < nsend; n = n + 1) begin
                if (n == gl) pp_pulse_notch(w); else pp_pulse(w);
                #((ppw[n] - 300) * 1000);
            end
            pp_pulse(w);
            #((gapus - 300) * 1000);
        end
    endtask

    //--------------------------------------------------------------------------
    // register offsets
    //--------------------------------------------------------------------------
    localparam [11:0] R_CTRL = 12'h000, R_STAT = 12'h004, R_FRM = 12'h008, R_ERR = 12'h00C,
                      R_AGE  = 12'h010, R_TOUT = 12'h014, R_BAUD = 12'h018, R_SYNC = 12'h01C,
                      R_SWC  = 12'h020, R_ATH  = 12'h024, R_TTH  = 12'h028, R_CH0 = 12'h040,
                      R_CAP  = 12'hF00, R_CAP2 = 12'hF04, R_VER  = 12'hF08, R_ID   = 12'hF0C,
                      R_CAP3 = 12'hF10;

    integer n;

    initial begin
        chv[0] = 11'd172;  chv[1] = 11'd992;  chv[2] = 11'd1811; chv[3] = 11'd1000;
        chv[4] = 11'd1500; chv[5] = 11'd200;  chv[6] = 11'd1700; chv[7] = 11'd666;
        for (n = 8; n < 16; n = n + 1) chv[n] = 11'd992;
        ppw[0] = 600;  ppw[1] = 750;  ppw[2] = 900;  ppw[3] = 1400;
        ppw[4] = 800;  ppw[5] = 1300; ppw[6] = 1000; ppw[7] = 1200;

        #200 rst_n = 1'b1;
        #400;

        //======================================================================
        // 1. reset state, capability registers, bus errors
        //======================================================================
        apb_rd(0, R_CAP);   chk("A CAP",   rd, 32'h5243_0C08);
        apb_rd(0, R_CAP2);  chk("A CAP2",  rd, 32'h000F_080A);
        apb_rd(0, R_VER);   chk("A VER",   rd, 32'h0001_0000);
        apb_rd(0, R_ID);    chk("A ID",    rd, 32'h0000_5243);
        apb_rd(0, R_CAP3);  chk("A CAP3",  rd, 32'h0000_610F);
        apb_rd(0, R_CTRL);  chk("A CTRL reset", rd, 32'h4);
        apb_rd(0, R_STAT);  chk("A STATUS reset (failsafe)", rd, 32'h2);
        apb_rd(0, R_TOUT);  chk("A TIMEOUT reset", rd, 32'd100);
        apb_rd(0, R_SYNC);  chk("A SYNC reset", rd, 32'd3000);
        apb_rd(0, R_BAUD);  chk("A BAUD const", rd, 32'd500);
        apb_rd(0, R_CH0);   chk("A CH0 before first frame", rd, 32'd0);
        chk("A rc_failsafe after reset", a_fs, 1'b1);
        chk("A rc_valid after reset",    a_valid, 1'b0);
        apb_wr(0, R_FRM, 32'd5);     chk("A write to RO -> PSLVERR", er, 1'b1);
        apb_rd(0, 12'h100);          chk("A unmapped -> PSLVERR", er, 1'b1);
        apb_rd(0, 12'h002);          chk("A unaligned -> PSLVERR", er, 1'b1);
        apb_rd(0, R_STAT);           chk("A mapped read -> no PSLVERR", er, 1'b0);

        apb_rd(1, R_CAP);   chk("B CAP",   rd, 32'h5243_0B04);
        apb_rd(1, R_CAP2);  chk("B CAP2",  rd, 32'h0071_0408);
        apb_rd(1, R_CAP3);  chk("B CAP3",  rd, 32'h0000_5971);
        apb_rd(1, R_BAUD);  chk("B BAUD reg reset", rd, 32'd500);
        apb_rd(1, R_SWC);   chk("B SW_CTRL RAZ", rd, 32'd0);
        chk("B SW_CTRL read no error", er, 1'b0);
        apb_rd(1, R_CH0 + 12'd16);  chk("B CH4 does not exist -> PSLVERR", er, 1'b1);

        apb_rd(2, R_CAP);   chk("C CAP (RD16: no ID in the high half)", rd, 32'h0000_0B06);
        apb_rd(2, R_CAP2);  chk("C CAP2",  rd, 32'h0000_080A);
        apb_rd(2, R_VER);   chk("C VER (RD16)", rd, 32'h0000_0100);
        apb_rd(2, R_ID);    chk("C ID",    rd, 32'h0000_5243);
        apb_rd(2, R_CAP3);  chk("C CAP3",  rd, 32'h0000_428E);
        apb_rd(2, R_SYNC);  chk("C SYNC fixed 2**11 us", rd, 32'd2048);
        apb_wr(2, R_SYNC, 32'd1234);
        apb_rd(2, R_SYNC);  chk("C SYNC write ignored", rd, 32'd2048);

        //======================================================================
        // 2. A: SBUS
        //======================================================================
        apb_wr(0, R_TOUT, 32'd30);
        apb_wr(0, R_SWC,  32'h0000_0001);            // ARM_CH = 1, THR_CH = 0, no inversion
        apb_wr(0, R_ATH,  32'd1500);
        apb_wr(0, R_TTH,  32'd300);
        apb_rd(0, R_SWC);  chk("A SW_CTRL readback", rd, 32'h0000_0001);
        apb_wr(0, R_CTRL, 32'h5);                    // EN | INV, SBUS
        #200000;
        bp = 10000;

        sb_frame(0, 4'h0, -1, 0, 0);                 // good frame
        #100000;
        apb_rd(0, R_STAT);  chk("A SBUS f1 STATUS", rd, 32'h121);            // FRESH NEW THR_LOW
        apb_rd(0, R_FRM);   chk("A SBUS f1 FRAMES", rd, 32'd1);
        apb_rd(0, R_ERR);   chk("A SBUS f1 ERRORS", rd, 32'd0);
        for (n = 0; n < 8; n = n + 1) begin
            apb_rd(0, R_CH0 + 4*n);
            chk("A SBUS channel", rd, chv[n]);
        end
        chk("A rc_data_o ch2", a_data[2*12 +: 12], 32'd1811);
        chk("A frame pulses", a_frames, 1);
        chk("A rc_failsafe", a_fs, 1'b0);
        chk("A rc_valid",    a_valid, 1'b1);
        chk("A rc_arm",      a_arm, 1'b0);
        chk("A rc_thr_low",  a_thr, 1'b1);
        apb_wr(0, R_STAT, 32'h20);                    // clear NEW
        apb_rd(0, R_STAT);  chk("A NEW cleared", rd, 32'h101);

        sb_frame(0, 4'h0, 5, 0, 0);                   // parity error in data byte 5
        apb_rd(0, R_ERR);   chk("A parity error counted", rd, 32'd1);
        apb_rd(0, R_FRM);   chk("A FRAMES unchanged", rd, 32'd1);
        apb_rd(0, R_STAT);  chk("A ERRSEEN set", rd, 32'h141);
        apb_rd(0, R_CH0);   chk("A ch0 kept after bad frame", rd, 32'd172);

        sb_frame(0, 4'h0, -1, 1, 0);                  // wrong header
        apb_rd(0, R_ERR);   chk("A header error counted", rd, 32'd2);
        sb_frame(0, 4'h0, -1, 0, 1);                  // wrong end byte
        apb_rd(0, R_ERR);   chk("A end byte error counted", rd, 32'd3);
        apb_rd(0, R_FRM);   chk("A FRAMES still 1", rd, 32'd1);

        chv[1] = 11'd1700;
        sb_frame(0, 4'hF, -1, 0, 0);                  // all flags set
        #100000;
        apb_rd(0, R_STAT);  chk("A all status bits", rd, 32'h1FF);
        apb_rd(0, R_FRM);   chk("A FRAMES = 2", rd, 32'd2);
        chk("A rc_failsafe from SBUS flag", a_fs, 1'b1);
        chk("A rc_arm", a_arm, 1'b1);

        sb_frame(0, 4'h0, -1, 0, 0);                  // healthy again
        #100000;
        apb_rd(0, R_STAT);  chk("A recovered STATUS", rd, 32'h1E1);
        apb_rd(0, R_FRM);   chk("A FRAMES = 3", rd, 32'd3);
        chk("A rc_failsafe cleared", a_fs, 1'b0);

        sb_partial(0, 10);                            // truncated frame: no error, no commit
        apb_rd(0, R_FRM);   chk("A truncated: FRAMES = 3", rd, 32'd3);
        apb_rd(0, R_ERR);   chk("A truncated: ERRORS = 3", rd, 32'd3);
        sb_frame(0, 4'h0, -1, 0, 0);                  // resync after the gap
        #100000;
        apb_rd(0, R_FRM);   chk("A resync: FRAMES = 4", rd, 32'd4);
        chk("A frame pulses total", a_frames, 4);

        apb_wr(0, R_CTRL, 32'hD);                     // EN | INV | CLR
        apb_rd(0, R_FRM);   chk("A CLR FRAMES", rd, 32'd0);
        apb_rd(0, R_ERR);   chk("A CLR ERRORS", rd, 32'd0);
        apb_rd(0, R_STAT);  chk("A CLR STATUS", rd, 32'h181);

        #35000000;                                    // 35 ms silence > 30 ms timeout
        apb_rd(0, R_STAT);  chk("A link lost STATUS (arm/thr hold)", rd, 32'h182);
        apb_rd(0, R_AGE);   chk("A AGE >= timeout", (rd >= 32'd30), 32'd1);
        chk("A rc_valid low", a_valid, 1'b0);
        chk("A rc_failsafe high", a_fs, 1'b1);

        apb_wr(0, R_CTRL, 32'h4);                     // EN = 0
        #1000;
        apb_rd(0, R_STAT);  chk("A disabled STATUS", rd, 32'h002);
        apb_rd(0, R_CH0);   chk("A disabled CH0 reads 0", rd, 32'd0);
        chk("A rc_arm cleared", a_arm, 1'b0);

        //======================================================================
        // 3. A: PPM
        //======================================================================
        apb_wr(0, R_SYNC, 32'd2000);
        apb_wr(0, R_SWC,  32'h0000_0001);
        apb_wr(0, R_ATH,  32'd700);                   // ch1 = 750 us  -> arm
        apb_wr(0, R_TTH,  32'd650);                   // ch0 = 600 us  -> throttle low
        apb_wr(0, R_CTRL, 32'hF);                     // EN | MODE | INV | CLR
        #3000000;
        pp_frame(0, -1, 8, 2500);                     // f1 (sets the lock)
        pp_frame(0, -1, 8, 2500);                     // commits f1
        pp_frame(0, -1, 8, 2500);                     // commits f2
        pp_frame(0, -1, 8, 2500);                     // commits f3
        apb_rd(0, R_FRM);   chk("A PPM FRAMES = 3", rd, 32'd3);
        apb_rd(0, R_ERR);   chk("A PPM ERRORS = 0", rd, 32'd0);
        for (n = 0; n < 8; n = n + 1) begin
            apb_rd(0, R_CH0 + 4*n);
            chk_near("A PPM channel", rd, ppw[n]);
        end
        apb_rd(0, R_STAT);
        chk("A PPM fresh",   rd[0], 1'b1);
        chk("A PPM failsafe", rd[1], 1'b0);
        chk("A PPM arm",     rd[7], 1'b1);
        chk("A PPM thr_low", rd[8], 1'b1);

        pp_frame(0, 3, 8, 2500);                      // notch in channel 3 (commits f4)
        pp_frame(0, -1, 8, 2500);                     // commits the notched frame
        apb_rd(0, R_FRM);   chk("A PPM FRAMES = 5", rd, 32'd5);
        apb_rd(0, R_ERR);   chk("A glitch ignored: ERRORS = 0", rd, 32'd0);
        apb_rd(0, R_CH0 + 12);  chk_near("A glitch ignored: ch3", rd, ppw[3]);

        pp_frame(0, -1, 4, 2500);                     // short frame: only 4 channels
        pp_frame(0, -1, 8, 2500);                     // reports the short frame
        pp_frame(0, -1, 8, 2500);                     // commits
        apb_rd(0, R_ERR);   chk("A short PPM frame counted", rd, 32'd1);
        apb_rd(0, R_FRM);   chk("A PPM FRAMES = 7", rd, 32'd7);
        apb_rd(0, R_STAT);  chk("A ERRSEEN after short frame", rd[6], 1'b1);

        apb_wr(0, R_CTRL, 32'h4);                     // EN = 0
        #1000;
        apb_rd(0, R_STAT);  chk("A PPM disabled (ERRSEEN is sticky, survives EN = 0)", rd, 32'h042);

        //======================================================================
        // 4. B: lean SBUS at 200 kbaud (BAUD_DIV written), 1 ms tick from outside
        //======================================================================
        apb_wr(1, R_BAUD, 32'd250);
        apb_rd(1, R_BAUD);  chk("B BAUD written", rd, 32'd250);
        apb_wr(1, R_TOUT, 32'd10);
        apb_wr(1, R_CTRL, 32'h5);
        #200000;
        bp = 5000;
        sb_frame(1, 4'h0, -1, 0, 0);
        #100000;
        apb_rd(1, R_STAT);  chk("B f1 STATUS", rd, 32'h21);
        apb_rd(1, R_FRM);   chk("B FRAMES is RAZ", rd, 32'd0);
        for (n = 0; n < 4; n = n + 1) begin
            apb_rd(1, R_CH0 + 4*n);
            chk("B channel", rd, chv[n]);
        end
        chk("B rc_data_o ch3", b_data[3*11 +: 11], chv[3]);
        chk("B frame pulses", b_frames, 1);
        chk("B arm tied low", b_arm, 1'b0);

        sb_frame(1, 4'h0, 3, 0, 0);                   // parity error
        chk("B bad frame not committed", b_frames, 1);
        sb_frame(1, 4'h0, -1, 0, 0);
        chk("B next frame committed", b_frames, 2);

        #13000000;                                    // 13 ms > 10 ms timeout
        apb_rd(1, R_STAT);  chk("B link lost (NEW still set)", rd, 32'h22);
        chk("B rc_valid low", b_valid, 1'b0);

        //======================================================================
        // 5. C: PPM only, normal then inverted waveform
        //======================================================================
        apb_wr(2, R_TOUT, 32'd50);
        apb_wr(2, R_SWC,  32'h0000_0005);             // ARM_CH = 5
        apb_wr(2, R_ATH,  32'd68);                    // coarse: (1100 us >> 1) >> 3 ; ch5 = 1300 us -> arm
        apb_wr(2, R_CTRL, 32'h7);                     // EN | MODE | INV
        #4000000;
        pp_frame(2, -1, 8, 3500);
        pp_frame(2, -1, 8, 3500);
        pp_frame(2, -1, 8, 3500);
        pp_frame(2, -1, 8, 3500);
        apb_rd(2, R_FRM);   chk("C FRAMES = 3", rd, 32'd3);
        for (n = 0; n < 6; n = n + 1) begin
            apb_rd(2, R_CH0 + 4*n);
            chk_near("C channel (us / 2)", rd, ppw[n] / 2);
            chk("C reads fit 16 bits", rd[31:16], 16'd0);
        end
        chk("C frame pulses", c_frames, 3);
        chk("C rc_arm", c_arm, 1'b1);
        chk("C rc_valid", c_valid, 1'b1);

        apb_wr(2, R_CTRL, 32'h6);                     // EN = 0, INV stays 1
        #1000;
        pinv = 1'b1;  rcp[2] = 1'b1;                  // inverted waveform: idle high
        apb_wr(2, R_CTRL, 32'h2);                     // INV = 0 (EN still 0)
        #1000;
        ppw[0] = 650;
        apb_wr(2, R_CTRL, 32'hB);                     // EN | MODE | INV = 0 | CLR
        #4000000;
        pp_frame(2, -1, 8, 3500);
        pp_frame(2, -1, 8, 3500);
        pp_frame(2, -1, 8, 3500);
        apb_rd(2, R_FRM);   chk("C inverted: FRAMES = 2", rd, 32'd2);
        apb_rd(2, R_CH0);   chk_near("C inverted: ch0 (us / 2)", rd, 325);

        //======================================================================
        // report
        //======================================================================
        if (nerr == 0) $display("TB RESULT: PASS (%0d checks)", nchk);
        else           $display("TB RESULT: FAIL (%0d errors / %0d checks)", nerr, nchk);
        $finish;
    end

    initial begin
        #700000000;
        $display("TB RESULT: FAIL (watchdog timeout, %0d errors / %0d checks)", nerr, nchk);
        $finish;
    end

endmodule
