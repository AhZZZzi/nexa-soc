//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_prefilter.v
//  Module      : tb_nexa_prefilter
//  Description : Self-checking testbench for nexa_prefilter (DSP / IIR biquad).
//                Tests:
//                  T1: APB reset values, INFO, default B0=0x4000, RO/unmapped
//                      PSLVERR, byte strobes on coefficients
//                  T2: Bypass mode (CTRL.EN=0) & state preset re-arm on EN=1
//                  T3: Bit-accurate 2-section cascade (LPF + Notch) across 3
//                      independent axes vs fixed-point DF-I reference model
//                  T4: Step response preset (zero transient on unity-DC LPF)
//                  T5: Coefficient write lock while BUSY
//                  T6: Overrun detection, OVERRUN counter, STATUS[1] W1C clear
//                  T7: 24-bit & 16-bit saturation guard under unstable poles
//                  T8: Expandability check: AXES=1, NSEC=6 (> 4 sections!)
//                Prints "TB RESULT: PASS" or "TB RESULT: FAIL (n errors)".
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_prefilter;

    localparam AXES = 3;
    localparam NSEC = 2;

    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    // Primary DUT (AXES=3, NSEC=2)
    reg         psel    = 1'b0;
    reg         penable = 1'b0;
    reg         pwrite  = 1'b0;
    reg  [11:0] paddr   = 12'd0;
    reg  [31:0] pwdata  = 32'd0;
    reg  [3:0]  pstrb   = 4'hF;
    wire [31:0] prdata;
    wire        pready;
    wire        pslverr;

    reg               in_valid = 1'b0;
    reg  [AXES*16-1:0] in_data = {AXES*16{1'b0}};
    wire              out_valid;
    wire [AXES*16-1:0] out_data;
    wire              busy;

    nexa_prefilter #(.AXES(AXES), .NSEC(NSEC)) dut (
        .clk(clk), .rst_n(rst_n),
        .psel(psel), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb), .prdata(prdata), .pready(pready), .pslverr(pslverr),
        .in_valid_i(in_valid), .in_data_i(in_data),
        .out_valid_o(out_valid), .out_data_o(out_data), .busy_o(busy)
    );

    // Secondary expanded-section DUT (AXES=1, NSEC=6)
    reg         u6_psel = 1'b0, u6_penable = 1'b0, u6_pwrite = 1'b0;
    reg  [11:0] u6_paddr = 12'd0;
    reg  [31:0] u6_pwdata = 32'd0;
    wire [31:0] u6_prdata;
    wire        u6_pready, u6_pslverr;
    reg         u6_in_valid = 1'b0;
    reg  [15:0] u6_in_data  = 16'd0;
    wire        u6_out_valid, u6_busy;
    wire [15:0] u6_out_data;

    nexa_prefilter #(.AXES(1), .NSEC(6)) dut6 (
        .clk(clk), .rst_n(rst_n),
        .psel(u6_psel), .penable(u6_penable), .pwrite(u6_pwrite), .paddr(u6_paddr),
        .pwdata(u6_pwdata), .pstrb(4'hF), .prdata(u6_prdata), .pready(u6_pready), .pslverr(u6_pslverr),
        .in_valid_i(u6_in_valid), .in_data_i(u6_in_data),
        .out_valid_o(u6_out_valid), .out_data_o(u6_out_data), .busy_o(u6_busy)
    );

    //--------------------------------------------------------------------------
    // Helpers
    //--------------------------------------------------------------------------
    integer errors = 0;

    task check;
        input cond;
        input [8*64:1] msg;
        begin
            if (!cond) begin
                errors = errors + 1;
                if (errors <= 30) $display("[%0t] FAIL: %0s", $time, msg);
            end
        end
    endtask

    task check_eq;
        input [31:0] got;
        input [31:0] exp;
        input [8*64:1] msg;
        begin
            if (got !== exp) begin
                errors = errors + 1;
                if (errors <= 30)
                    $display("[%0t] FAIL: %0s (got=%08x exp=%08x)", $time, msg, got, exp);
            end
        end
    endtask

    task apb_wr;
        input [11:0] a;
        input [31:0] d;
        input [3:0]  st;
        output       err;
        integer t;
        begin
            @(posedge clk); #1;
            psel = 1'b1; penable = 1'b0; pwrite = 1'b1;
            paddr = a; pwdata = d; pstrb = st;
            @(posedge clk); #1;
            penable = 1'b1;
            t = 0;
            while (!pready && t < 20) begin @(posedge clk); #1; t = t + 1; end
            err = pslverr;
            @(posedge clk); #1;
            psel = 1'b0; penable = 1'b0; pwrite = 1'b0; pstrb = 4'hF;
        end
    endtask

    task apb_wr_ok;
        input [11:0] a;
        input [31:0] d;
        reg err;
        begin
            apb_wr(a, d, 4'hF, err);
            check(!err, "expected PSLVERR=0 on apb_wr");
        end
    endtask

    task apb_rd;
        input  [11:0] a;
        output [31:0] d;
        output        err;
        integer t;
        begin
            @(posedge clk); #1;
            psel = 1'b1; penable = 1'b0; pwrite = 1'b0; paddr = a;
            @(posedge clk); #1;
            penable = 1'b1;
            t = 0;
            while (!pready && t < 20) begin @(posedge clk); #1; t = t + 1; end
            d   = prdata;
            err = pslverr;
            @(posedge clk); #1;
            psel = 1'b0; penable = 1'b0;
        end
    endtask

    task apb_rd_ok;
        input  [11:0] a;
        output [31:0] d;
        reg err;
        begin
            apb_rd(a, d, err);
            check(!err, "expected PSLVERR=0 on apb_rd");
        end
    endtask

    function [11:0] coeff_addr;
        input integer ax;
        input integer sec;
        input integer k;
        begin
            coeff_addr = 12'h040 + ((ax * NSEC + sec) << 5) + (k << 2);
        end
    endfunction

    task set_biquad;
        input integer ax;
        input integer sec;
        input signed [15:0] b0, b1, b2, a1, a2;
        begin
            apb_wr_ok(coeff_addr(ax, sec, 0), {{16{b0[15]}}, b0});
            apb_wr_ok(coeff_addr(ax, sec, 1), {{16{b1[15]}}, b1});
            apb_wr_ok(coeff_addr(ax, sec, 2), {{16{b2[15]}}, b2});
            apb_wr_ok(coeff_addr(ax, sec, 3), {{16{a1[15]}}, a1});
            apb_wr_ok(coeff_addr(ax, sec, 4), {{16{a2[15]}}, a2});
        end
    endtask

    //--------------------------------------------------------------------------
    // Bit-accurate golden DF-I biquad reference model (mirrors RTL arithmetic)
    //--------------------------------------------------------------------------
    reg signed [15:0] ref_cf  [0:AXES*NSEC*5-1];
    reg signed [15:0] ref_x1  [0:AXES*NSEC-1];
    reg signed [15:0] ref_x2  [0:AXES*NSEC-1];
    reg signed [23:0] ref_y1  [0:AXES*NSEC-1];
    reg signed [23:0] ref_y2  [0:AXES*NSEC-1];
    reg [AXES-1:0]    ref_init;

    function signed [23:0] ref_sat24;
        input signed [47:0] v;
        begin
            if (v > 48'sd8388607)       ref_sat24 = 24'sh7FFFFF;
            else if (v < -48'sd8388608) ref_sat24 = 24'sh800000;
            else                        ref_sat24 = v[23:0];
        end
    endfunction

    function signed [15:0] ref_sat16;
        input signed [47:0] v;
        begin
            if (v > 48'sd32767)       ref_sat16 = 16'sh7FFF;
            else if (v < -48'sd32768) ref_sat16 = 16'sh8000;
            else                      ref_sat16 = v[15:0];
        end
    endfunction

    task ref_step_sample;
        input  signed [15:0] s0, s1, s2;
        output signed [15:0] o0, o1, o2;
        integer a, sc, st, cbase;
        reg signed [15:0] xin, cur_x1, cur_x2, ov;
        reg signed [23:0] cur_y1, cur_y2, yn;
        reg signed [47:0] accf, accb, tot;
        begin
            for (a = 0; a < AXES; a = a + 1) begin
                xin = (a == 0) ? s0 : ((a == 1) ? s1 : s2);
                for (sc = 0; sc < NSEC; sc = sc + 1) begin
                    st = a * NSEC + sc;
                    cbase = st * 5;
                    if (ref_init[a]) begin
                        cur_x1 = xin; cur_x2 = xin;
                        cur_y1 = {xin, 8'd0}; cur_y2 = {xin, 8'd0};
                    end else begin
                        cur_x1 = ref_x1[st]; cur_x2 = ref_x2[st];
                        cur_y1 = ref_y1[st]; cur_y2 = ref_y2[st];
                    end
                    accf = ($signed({{32{xin[15]}},    xin})    * $signed({{32{ref_cf[cbase + 0][15]}}, ref_cf[cbase + 0]})) +
                           ($signed({{32{cur_x1[15]}}, cur_x1}) * $signed({{32{ref_cf[cbase + 1][15]}}, ref_cf[cbase + 1]})) +
                           ($signed({{32{cur_x2[15]}}, cur_x2}) * $signed({{32{ref_cf[cbase + 2][15]}}, ref_cf[cbase + 2]}));
                    accb = ($signed({{24{cur_y1[23]}}, cur_y1}) * $signed({{32{ref_cf[cbase + 3][15]}}, ref_cf[cbase + 3]})) +
                           ($signed({{24{cur_y2[23]}}, cur_y2}) * $signed({{32{ref_cf[cbase + 4][15]}}, ref_cf[cbase + 4]}));
                    tot  = (accf <<< 8) - accb;
                    yn   = ref_sat24(tot >>> 14);
                    ov   = ref_sat16(($signed({{24{yn[23]}}, yn}) + 48'sd128) >>> 8);
                    ref_x2[st] = cur_x1;
                    ref_x1[st] = xin;
                    ref_y2[st] = cur_y1;
                    ref_y1[st] = yn;
                    xin = ov;
                end
                ref_init[a] = 1'b0;
                if (a == 0)      o0 = ov;
                else if (a == 1) o1 = ov;
                else             o2 = ov;
            end
        end
    endtask

    task push_and_wait;
        input  signed [15:0] s0, s1, s2;
        output signed [15:0] y0, y1, y2;
        integer t;
        begin
            @(posedge clk); #1;
            in_data  = {s2, s1, s0};
            in_valid = 1'b1;
            @(posedge clk); #1;
            in_valid = 1'b0;
            t = 0;
            while (!out_valid && t < 500) begin @(posedge clk); #1; t = t + 1; end
            check(t < 500, "out_valid timeout");
            y0 = out_data[15:0];
            y1 = out_data[31:16];
            y2 = out_data[47:32];
        end
    endtask

    // u6 APB + sample tasks
    task u6_apb_wr_ok;
        input [11:0] a;
        input [31:0] d;
        integer t;
        begin
            @(posedge clk); #1;
            u6_psel = 1'b1; u6_penable = 1'b0; u6_pwrite = 1'b1; u6_paddr = a; u6_pwdata = d;
            @(posedge clk); #1;
            u6_penable = 1'b1;
            t = 0;
            while (!u6_pready && t < 20) begin @(posedge clk); #1; t = t + 1; end
            check(!u6_pslverr, "u6 apb_wr PSLVERR");
            @(posedge clk); #1;
            u6_psel = 1'b0; u6_penable = 1'b0; u6_pwrite = 1'b0;
        end
    endtask

    task u6_apb_rd_ok;
        input  [11:0] a;
        output [31:0] d;
        integer t;
        begin
            @(posedge clk); #1;
            u6_psel = 1'b1; u6_penable = 1'b0; u6_pwrite = 1'b0; u6_paddr = a;
            @(posedge clk); #1;
            u6_penable = 1'b1;
            t = 0;
            while (!u6_pready && t < 20) begin @(posedge clk); #1; t = t + 1; end
            check(!u6_pslverr, "u6 apb_rd PSLVERR");
            d = u6_prdata;
            @(posedge clk); #1;
            u6_psel = 1'b0; u6_penable = 1'b0;
        end
    endtask

    //--------------------------------------------------------------------------
    // Test sequence
    //--------------------------------------------------------------------------
    integer i, n, t;
    reg [31:0] rd;
    reg        err;
    reg signed [15:0] y0, y1, y2, e0, e1, e2, x0, x1, x2;

    initial begin
        for (i = 0; i < AXES*NSEC*5; i = i + 1)
            ref_cf[i] = ((i % 5) == 0) ? 16'sh4000 : 16'sh0000;
        ref_init = {AXES{1'b1}};

        repeat (6) @(posedge clk);
        rst_n = 1'b1;
        repeat (4) @(posedge clk);

        // ------------------------------------------------------------------
        // T1: APB reset defaults, INFO, passthrough coeffs, PSLVERR, strobes
        // ------------------------------------------------------------------
        $display("T1: APB reset, INFO, default B0=0x4000, PSLVERR, byte strobes");
        apb_rd_ok(12'h000, rd); check_eq(rd, 32'd0, "CTRL == 0");
        apb_rd_ok(12'h004, rd); check_eq(rd, 32'd0, "STATUS == 0");
        apb_rd_ok(12'h008, rd); check_eq(rd, 32'd0, "SAMPLES == 0");
        apb_rd_ok(12'h00C, rd); check_eq(rd, 32'd0, "OVERRUN == 0");
        apb_rd_ok(12'h010, rd); check_eq(rd, 32'h0002_0301, "INFO == {NSEC=2, AXES=3, VER=1}");
        apb_rd_ok(coeff_addr(0, 0, 0), rd); check_eq(rd, 32'h0000_4000, "Default B0 == 1.0 (0x4000)");
        apb_rd_ok(coeff_addr(2, 1, 3), rd); check_eq(rd, 32'h0000_0000, "Default A1 == 0");

        // RO / unmapped PSLVERR
        apb_wr(12'h008, 32'h1, 4'hF, err); check(err, "Write RO SAMPLES -> PSLVERR");
        apb_wr(12'h00C, 32'h1, 4'hF, err); check(err, "Write RO OVERRUN -> PSLVERR");
        apb_wr(12'h010, 32'h1, 4'hF, err); check(err, "Write RO INFO -> PSLVERR");
        apb_wr(12'h400, 32'h1, 4'hF, err); check(err, "Write RO OUT[0] -> PSLVERR");
        apb_wr(coeff_addr(0, 0, 5), 32'h1, 4'hF, err); check(err, "Write invalid k=5 -> PSLVERR");
        apb_rd(12'h014, rd, err); check(err, "Read unmapped 0x014 -> PSLVERR");
        apb_rd(12'h40C, rd, err); check(err, "Read OUT[3] when AXES=3 -> PSLVERR");

        // Byte strobes on signed coefficient B1
        apb_wr_ok(coeff_addr(1, 0, 1), 32'h0000_1234);
        apb_wr(coeff_addr(1, 0, 1), 32'hFFFF_AB56, 4'b0001, err); check(!err, "strb=0001 OK");
        apb_rd_ok(coeff_addr(1, 0, 1), rd); check_eq(rd, 32'h0000_1256, "strb updated LSB only");
        apb_wr(coeff_addr(1, 0, 1), 32'h0000_8000, 4'b0010, err); check(!err, "strb=0010 OK");
        apb_rd_ok(coeff_addr(1, 0, 1), rd); check_eq(rd, 32'hFFFF_8056, "MSB sign-extended on read");
        apb_wr_ok(coeff_addr(1, 0, 1), 32'h0000_0000);

        // ------------------------------------------------------------------
        // T2: Bypass mode (EN=0)
        // ------------------------------------------------------------------
        $display("T2: Bypass mode (EN=0)");
        push_and_wait(-16'sd321, 16'sd1234, -16'sd20000, y0, y1, y2);
        check(!busy, "Bypass finishes in 1 cycle (not busy)");
        check(y0 == -16'sd321 && y1 == 16'sd1234 && y2 == -16'sd20000, "Bypass output matches input");
        apb_rd_ok(12'h400, rd); check_eq(rd, 32'hFFFF_FEBF, "OUT[0] register matches -321");
        apb_rd_ok(12'h404, rd); check_eq(rd, 32'h0000_04D2, "OUT[1] register matches 1234");
        apb_rd_ok(12'h408, rd); check_eq(rd, 32'hFFFF_B1E0, "OUT[2] register matches -20000");

        // ------------------------------------------------------------------
        // T3: Bit-accurate 2-section IIR cascade (LPF + Notch) across 3 axes
        // ------------------------------------------------------------------
        $display("T3: Bit-accurate 2-section IIR cascade across 3 independent axes");
        // Axis 0: Sec 0 = 1st-order IIR LPF (alpha=0.25 -> b0=0x1000, b1=0, b2=0, a1=-0x3000, a2=0, DC gain=1.0)
        //         Sec 1 = 2nd-order LPF (b0=0x0800, b1=0x1000, b2=0x0800, a1=-0x4000 (-1.0), a2=0x2000 (+0.5)) -> sum(b)/(1+a1+a2)=0.5/0.5=1.0!
        set_biquad(0, 0, 16'sh1000, 16'sh0000, 16'sh0000, -16'sd12288, 16'sh0000);
        ref_cf[0*5+0]=16'sh1000; ref_cf[0*5+1]=0; ref_cf[0*5+2]=0; ref_cf[0*5+3]=-16'sd12288; ref_cf[0*5+4]=0;
        set_biquad(0, 1, 16'sh0800, 16'sh1000, 16'sh0800, -16'sd16384, 16'sh2000);
        ref_cf[1*5+0]=16'sh0800; ref_cf[1*5+1]=16'sh1000; ref_cf[1*5+2]=16'sh0800; ref_cf[1*5+3]=-16'sd16384; ref_cf[1*5+4]=16'sh2000;

        // Axis 1: Sec 0 = FIR averaging [0.25, 0.5, 0.25] (b0=0x1000, b1=0x2000, b2=0x1000)
        //         Sec 1 = Notch at fs/4 (b0=0x2AAA, b1=0, b2=0x2AAA, a1=0, a2=0x1555 -> gain(fs/4)=0, DC=(2*0x2AAA)/(0x4000+0x1555)=1.0)
        set_biquad(1, 0, 16'sh1000, 16'sh2000, 16'sh1000, 16'sh0000, 16'sh0000);
        ref_cf[2*5+0]=16'sh1000; ref_cf[2*5+1]=16'sh2000; ref_cf[2*5+2]=16'sh1000; ref_cf[2*5+3]=0; ref_cf[2*5+4]=0;
        set_biquad(1, 1, 16'sh2AAA, 16'sh0000, 16'sh2AAA, 16'sh0000, 16'sh1555);
        ref_cf[3*5+0]=16'sh2AAA; ref_cf[3*5+1]=0; ref_cf[3*5+2]=16'sh2AAA; ref_cf[3*5+3]=0; ref_cf[3*5+4]=16'sh1555;

        // Axis 2: Negative gain scaling (-0.5) on sec 0, (-1.0) on sec 1 -> +0.5 total
        set_biquad(2, 0, -16'sd8192, 16'sd0, 16'sd0, 16'sd0, 16'sd0);
        ref_cf[4*5+0]=-16'sd8192; ref_cf[4*5+1]=0; ref_cf[4*5+2]=0; ref_cf[4*5+3]=0; ref_cf[4*5+4]=0;
        set_biquad(2, 1, -16'sd16384, 16'sd0, 16'sd0, 16'sd0, 16'sd0);
        ref_cf[5*5+0]=-16'sd16384; ref_cf[5*5+1]=0; ref_cf[5*5+2]=0; ref_cf[5*5+3]=0; ref_cf[5*5+4]=0;

        apb_wr_ok(12'h000, 32'd1); // EN = 1

        // T4: First constant sample (1000) after EN=1 must produce exact 1000 with zero transient on Axis 0!
        push_and_wait(16'sd1000, -16'sd2000, 16'sd400, y0, y1, y2);
        ref_step_sample(16'sd1000, -16'sd2000, 16'sd400, e0, e1, e2);
        check(y0 == 16'sd1000, "T4: Unity-DC LPF starts without transient (1000 -> 1000)");
        check(y0 === e0 && y1 === e1 && y2 === e2, "T3/T4 sample 0 matches bit-accurate model");

        // Feed 25 varying samples (step, impulse, alternating fs/4 tone, negative rates)
        for (n = 1; n < 25; n = n + 1) begin
            x0 = (n < 8) ? 16'sd1000 : ((n == 8) ? 16'sd12000 : -16'sd3000);
            // Notch input alternating +4000, 0, -4000, 0 (fs/4 resonance!)
            case (n & 3)
                0: x1 = 16'sd4000;
                1: x1 = 16'sd0;
                2: x1 = -16'sd4000;
                default: x1 = 16'sd0;
            endcase
            x2 = -16'sd100 * n[15:0];
            push_and_wait(x0, x1, x2, y0, y1, y2);
            ref_step_sample(x0, x1, x2, e0, e1, e2);
            if (y0 !== e0 || y1 !== e1 || y2 !== e2) begin
                $display("Mismatch sample %0d: DUT=(%0d,%0d,%0d) EXP=(%0d,%0d,%0d)", n, y0, y1, y2, e0, e1, e2);
            end
            check(y0 === e0 && y1 === e1 && y2 === e2, "Bit-accurate cascade output matches reference");
        end
        apb_rd_ok(12'h008, rd); check_eq(rd, 32'd25, "SAMPLES == 25");

        // Re-arm check: toggling EN=0 then EN=1 resets init state cleanly
        apb_wr_ok(12'h000, 32'd0);
        apb_wr_ok(12'h000, 32'd1);
        ref_init = {AXES{1'b1}};
        push_and_wait(-16'sd500, 16'sd600, 16'sd200, y0, y1, y2);
        ref_step_sample(-16'sd500, 16'sd600, 16'sd200, e0, e1, e2);
        check(y0 == -16'sd500, "Re-arm after EN=0->1 presets state cleanly");
        check(y0 === e0 && y1 === e1 && y2 === e2, "Post-rearm matches bit-accurate ref");

        // ------------------------------------------------------------------
        // T5 & T6: Busy coefficient lock & Overrun counter + W1C
        // ------------------------------------------------------------------
        $display("T5 & T6: Coefficient lock while BUSY & Overrun handling");
        @(posedge clk); #1;
        in_data = {16'sd100, 16'sd100, 16'sd100};
        in_valid = 1'b1;
        @(posedge clk); #1;
        in_valid = 1'b0;
        check(busy == 1'b1, "DUT became busy after in_valid_i");

        // Send 2 colliding samples while BUSY -> dropped & counted in OVERRUN
        repeat (3) @(posedge clk);
        #1; in_valid = 1'b1; @(posedge clk); #1; in_valid = 1'b0;
        repeat (3) @(posedge clk);
        #1; in_valid = 1'b1; @(posedge clk); #1; in_valid = 1'b0;

        // Attempt to overwrite B0 of axis 2 while BUSY -> must be ignored
        apb_wr_ok(coeff_addr(2, 0, 0), 32'h0000_1111);
        t = 0; while (!out_valid && t < 500) begin @(posedge clk); #1; t = t + 1; end
        check(t < 500, "Busy sample finished");

        apb_rd_ok(coeff_addr(2, 0, 0), rd);
        check_eq(rd, 32'hFFFF_E000, "Coeff unchanged while locked in BUSY");
        apb_rd_ok(12'h00C, rd); check_eq(rd, 32'd2, "OVERRUN counter == 2");
        apb_rd_ok(12'h004, rd); check_eq(rd, 32'd2, "STATUS.OVR sticky bit == 1");
        apb_wr_ok(12'h004, 32'h2); // W1C
        apb_rd_ok(12'h004, rd); check_eq(rd, 32'd0, "STATUS.OVR cleared after W1C");

        // ------------------------------------------------------------------
        // T7: Anti-wraparound saturation under unstable/high gain
        // ------------------------------------------------------------------
        $display("T7: 24-bit & 16-bit saturation protection");
        apb_wr_ok(12'h000, 32'd0); // reset states
        set_biquad(0, 0, 16'sh7FFF, 16'sd0, 16'sd0, -16'sd16384, 16'sd0); // ~2x gain with positive pole
        set_biquad(0, 1, 16'sh7FFF, 16'sd0, 16'sd0, 16'sd0, 16'sd0);
        apb_wr_ok(12'h000, 32'd1);
        // Feed large positive +30000 repeatedly -> must clamp cleanly to +32767 (0x7FFF), never wrap negative!
        for (n = 0; n < 4; n = n + 1) begin
            push_and_wait(16'sd30000, 16'sd0, 16'sd0, y0, y1, y2);
            check(y0 == 16'sd32767, "Positive saturation clamped at +32767");
        end
        // Feed large negative -30000 repeatedly -> must clamp cleanly to -32768
        apb_wr_ok(12'h000, 32'd0);
        apb_wr_ok(12'h000, 32'd1);
        for (n = 0; n < 4; n = n + 1) begin
            push_and_wait(-16'sd30000, 16'sd0, 16'sd0, y0, y1, y2);
            check(y0 == -16'sd32768, "Negative saturation clamped at -32768");
        end

        // ------------------------------------------------------------------
        // T8: Parameterized expandability check (AXES=1, NSEC=6)
        // ------------------------------------------------------------------
        $display("T8: Expanded cascade check (AXES=1, NSEC=6)");
        u6_apb_rd_ok(12'h010, rd);
        check_eq(rd, 32'h0006_0101, "dut6 INFO == {NSEC=6, AXES=1, VER=1}");
        // Program section 5 (6th section!) to scale by +0.5 (0x2000), others stay default 1.0
        u6_apb_wr_ok(12'h040 + (5 << 5), 32'h0000_2000);
        u6_apb_wr_ok(12'h000, 32'd1);
        @(posedge clk); #1;
        u6_in_data = 16'sd2400; u6_in_valid = 1'b1;
        @(posedge clk); #1;
        u6_in_valid = 1'b0;
        t = 0;
        while (!u6_out_valid && t < 300) begin @(posedge clk); #1; t = t + 1; end
        check(t < 300, "dut6 NSEC=6 finished without hanging");
        check($signed(u6_out_data) == 16'sd1200, "dut6 6-section output == 2400 * 0.5 = 1200");

        repeat (10) @(posedge clk);
        if (errors == 0) $display("TB RESULT: PASS");
        else             $display("TB RESULT: FAIL (%0d errors)", errors);
        $finish;
    end

endmodule
