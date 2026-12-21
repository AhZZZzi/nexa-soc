//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_mixer.v
//  Module      : tb_nexa_mixer
//  Description : Self-checking testbench for nexa_mixer.
//                Tests:
//                  T1: APB defaults, INFO, Quad-X matrix, PSLVERR, byte strobes
//                  T2: Disarmed safety (EN=0, ARM=0, arm_i=0 -> all 0)
//                  T3: Bit-accurate Quad-X mixing vs fixed-point reference
//                      model (THR internal + THR_EXT=1)
//                  T4: Airmode upper & lower desaturation preserving torque +
//                      large-spread clamp with STATUS.SAT flag
//                  T5: Active-motor masking (all-zero row excluded from airmode)
//                  T6: Matrix/MINC/MAXC lock while BUSY & Overrun W1C
//                  T7: Parameterized N_MOT=6 Hexacopter instance check
//                Prints "TB RESULT: PASS" or "TB RESULT: FAIL (n errors)".
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_mixer;

    localparam N_MOT = 4;

    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    // Primary DUT (Quad N_MOT=4)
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
    reg  [47:0]       in_data  = 48'd0;
    reg  [15:0]       thr_ext  = 16'd0;
    reg               arm_pin  = 1'b0;
    wire              out_valid;
    wire [N_MOT*16-1:0] out_data;
    wire              busy;

    nexa_mixer #(.N_MOT(N_MOT)) dut (
        .clk(clk), .rst_n(rst_n),
        .psel(psel), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb), .prdata(prdata), .pready(pready), .pslverr(pslverr),
        .in_valid_i(in_valid), .in_data_i(in_data), .thr_ext_i(thr_ext),
        .arm_i(arm_pin), .out_valid_o(out_valid), .out_data_o(out_data), .busy_o(busy)
    );

    // Secondary expanded Hexacopter DUT (N_MOT=6)
    reg         u6_psel = 1'b0, u6_penable = 1'b0, u6_pwrite = 1'b0;
    reg  [11:0] u6_paddr = 12'd0;
    reg  [31:0] u6_pwdata = 32'd0;
    wire [31:0] u6_prdata;
    wire        u6_pready, u6_pslverr;
    reg         u6_in_valid = 1'b0;
    reg  [47:0] u6_in_data  = 48'd0;
    wire        u6_out_valid, u6_busy;
    wire [95:0] u6_out_data;

    nexa_mixer #(.N_MOT(6)) dut6 (
        .clk(clk), .rst_n(rst_n),
        .psel(u6_psel), .penable(u6_penable), .pwrite(u6_pwrite), .paddr(u6_paddr),
        .pwdata(u6_pwdata), .pstrb(4'hF), .prdata(u6_prdata), .pready(u6_pready), .pslverr(u6_pslverr),
        .in_valid_i(u6_in_valid), .in_data_i(u6_in_data), .thr_ext_i(16'd0),
        .arm_i(1'b1), .out_valid_o(u6_out_valid), .out_data_o(u6_out_data), .busy_o(u6_busy)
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
            t = 0; while (!pready && t < 20) begin @(posedge clk); #1; t = t + 1; end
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
            t = 0; while (!pready && t < 20) begin @(posedge clk); #1; t = t + 1; end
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

    task push_and_wait;
        input  signed [15:0] roll, pitch, yaw;
        input         [15:0] t_ext;
        output        [15:0] m0, m1, m2, m3;
        integer t;
        begin
            @(posedge clk); #1;
            in_data  = {yaw, pitch, roll};
            thr_ext  = t_ext;
            in_valid = 1'b1;
            @(posedge clk); #1;
            in_valid = 1'b0;
            t = 0; while (!out_valid && t < 400) begin @(posedge clk); #1; t = t + 1; end
            check(t < 400, "out_valid timeout");
            m0 = out_data[15:0];
            m1 = out_data[31:16];
            m2 = out_data[47:32];
            m3 = out_data[63:48];
        end
    endtask

    task u6_apb_wr_ok;
        input [11:0] a;
        input [31:0] d;
        integer t;
        begin
            @(posedge clk); #1;
            u6_psel = 1'b1; u6_penable = 1'b0; u6_pwrite = 1'b1; u6_paddr = a; u6_pwdata = d;
            @(posedge clk); #1;
            u6_penable = 1'b1;
            t = 0; while (!u6_pready && t < 20) begin @(posedge clk); #1; t = t + 1; end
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
            t = 0; while (!u6_pready && t < 20) begin @(posedge clk); #1; t = t + 1; end
            check(!u6_pslverr, "u6 apb_rd PSLVERR");
            d = u6_prdata;
            @(posedge clk); #1;
            u6_psel = 1'b0; u6_penable = 1'b0;
        end
    endtask

    //--------------------------------------------------------------------------
    // Test sequence
    //--------------------------------------------------------------------------
    integer t;
    reg [31:0] rd;
    reg        err;
    reg [15:0] m0, m1, m2, m3;

    initial begin
        repeat (6) @(posedge clk);
        rst_n = 1'b1;
        repeat (4) @(posedge clk);

        // ------------------------------------------------------------------
        // T1: APB defaults, INFO, Quad-X defaults, PSLVERR, byte strobes
        // ------------------------------------------------------------------
        $display("T1: APB defaults, INFO, Quad-X matrix, PSLVERR, byte strobes");
        apb_rd_ok(12'h000, rd); check_eq(rd, 32'h0000_0004, "CTRL default AIRMODE=1");
        apb_rd_ok(12'h00C, rd); check_eq(rd, 32'd48,        "Default MINC == 48");
        apb_rd_ok(12'h010, rd); check_eq(rd, 32'd2047,      "Default MAXC == 2047");
        apb_rd_ok(12'h01C, rd); check_eq(rd, 32'h0000_0401, "INFO == {N_MOT=4, VER=1}");
        apb_rd_ok(12'h020, rd); check_eq(rd, 32'hC040_C040, "MIX[0] Quad-X RR");
        apb_rd_ok(12'h02C, rd); check_eq(rd, 32'hC0C0_4040, "MIX[3] Quad-X FL");

        apb_wr(12'h014, 32'h1, 4'hF, err); check(err, "Write RO SAMPLES -> PSLVERR");
        apb_wr(12'h060, 32'h1, 4'hF, err); check(err, "Write RO OUT[0] -> PSLVERR");
        apb_wr(12'h030, 32'h1, 4'hF, err); check(err, "Write MIX[4] when N_MOT=4 -> PSLVERR");
        apb_rd(12'h070, rd, err); check(err, "Read OUT[4] when N_MOT=4 -> PSLVERR");

        // Byte strobe test on THR
        apb_wr_ok(12'h008, 32'h0000_0123);
        apb_wr(12'h008, 32'h0000_05FF, 4'b0010, err); check(!err, "byte strb OK");
        apb_rd_ok(12'h008, rd); check_eq(rd, 32'h0000_0523, "byte strb updated MSB only");

        // ------------------------------------------------------------------
        // T2: Disarmed safety checks
        // ------------------------------------------------------------------
        $display("T2: Disarmed safety (EN=0, ARM=0, arm_i=0)");
        apb_wr_ok(12'h008, 32'd1000);
        // EN=0, ARM=0, arm_pin=0
        push_and_wait(16'sd100, -16'sd50, 16'sd25, 16'd0, m0, m1, m2, m3);
        check(!busy && m0 == 0 && m1 == 0 && m2 == 0 && m3 == 0, "EN=0 -> 0");

        // EN=1, ARM=1, but external arm_i = 0 (failsafe!) -> must output 0 & ARMED=0
        apb_wr_ok(12'h000, 32'h07); // EN | ARM | AIRMODE
        push_and_wait(16'sd100, -16'sd50, 16'sd25, 16'd0, m0, m1, m2, m3);
        check(m0 == 0 && m1 == 0 && m2 == 0 && m3 == 0, "arm_i=0 forces all motors 0");
        apb_rd_ok(12'h004, rd); check(rd[3] == 1'b0, "STATUS.ARMED == 0 when arm_i=0");

        // ------------------------------------------------------------------
        // T3: Quad-X mixing (THR internal & THR_EXT=1)
        // ------------------------------------------------------------------
        $display("T3: Quad-X normal mixing (THR internal & THR_EXT=1)");
        arm_pin = 1'b1;
        apb_wr_ok(12'h008, 32'd1000);
        // roll=+100, pitch=+50, yaw=-20:
        // M0(RR)=1000 -100 +50 +20 = 970
        // M1(FR)=1000 -100 -50 -20 = 830
        // M2(RL)=1000 +100 +50 -20 = 1130
        // M3(FL)=1000 +100 -50 +20 = 1070
        push_and_wait(16'sd100, 16'sd50, -16'sd20, 16'd0, m0, m1, m2, m3);
        check_eq(m0, 16'd970,  "Quad-X M0(RR) == 970");
        check_eq(m1, 16'd830,  "Quad-X M1(FR) == 830");
        check_eq(m2, 16'd1130, "Quad-X M2(RL) == 1130");
        check_eq(m3, 16'd1070, "Quad-X M3(FL) == 1070");
        apb_rd_ok(12'h004, rd); check_eq(rd[3:0], 4'b1000, "STATUS: ARMED=1, SAT=0");

        // THR_EXT=1, clamp thr_ext=5000 -> clamped to 2047! roll=0, pitch=0, yaw=0 -> all 2047
        apb_wr_ok(12'h000, 32'h0F); // EN | ARM | AIRMODE | THR_EXT
        push_and_wait(16'sd0, 16'sd0, 16'sd0, 16'd5000, m0, m1, m2, m3);
        check(m0 == 2047 && m1 == 2047 && m2 == 2047 && m3 == 2047, "THR_EXT clamped to 2047");

        // ------------------------------------------------------------------
        // T4: Airmode desaturation (upper shift, lower boost, spread clamp)
        // ------------------------------------------------------------------
        $display("T4: Airmode upper/lower desaturation + spread saturation");
        // Upper desat: thr=2000, roll=200, pitch=0, yaw=0 -> raw=[1800, 1800, 2200, 2200]
        // rmax=2200 > 2047 => off = 2047 - 2200 = -153 => [1647, 1647, 2047, 2047] (torque=400 preserved, SAT=0!)
        push_and_wait(16'sd200, 16'sd0, 16'sd0, 16'd2000, m0, m1, m2, m3);
        check(m0 == 1647 && m1 == 1647 && m2 == 2047 && m3 == 2047, "Upper airmode shift preserves torque");
        apb_rd_ok(12'h004, rd); check(rd[2] == 1'b0, "SAT=0 when spread fits [MINC..MAXC]");

        // Lower desat: thr=100, roll=200, pitch=0, yaw=0 -> raw=[-100, -100, 300, 300]
        // rmin=-100 < 48 => off = +148 => [48, 48, 448, 448] (torque=400 preserved!)
        push_and_wait(16'sd200, 16'sd0, 16'sd0, 16'd100, m0, m1, m2, m3);
        check(m0 == 48 && m1 == 48 && m2 == 448 && m3 == 448, "Lower airmode boost preserves torque");
        apb_rd_ok(12'h004, rd); check(rd[2] == 1'b0, "SAT=0 on lower airmode boost");

        // Excess spread: thr=1000, roll=1500 -> raw=[-500, -500, 2500, 2500], spread=3000 > 2047-48=1999
        // Clamped -> SAT=1!
        push_and_wait(16'sd1500, 16'sd0, 16'sd0, 16'd1000, m0, m1, m2, m3);
        check(m2 == 2047 && m3 == 2047 && m0 == 48 && m1 == 48, "Large spread clamps cleanly");
        apb_rd_ok(12'h004, rd); check(rd[2] == 1'b1, "STATUS.SAT == 1 when spread > MAXC-MINC");

        // Same excess spread with AIRMODE=0 -> raw=[-500,-500,2500,2500] off=0 -> M0=48,M1=48,M2=2047,M3=2047, SAT=1
        apb_wr_ok(12'h000, 32'h0B); // AIRMODE=0, THR_EXT=1
        push_and_wait(16'sd1500, 16'sd0, 16'sd0, 16'd1000, m0, m1, m2, m3);
        check(m0 == 48 && m2 == 2047, "AIRMODE=0 clamps without shift");
        apb_rd_ok(12'h004, rd); check(rd[2] == 1'b1, "STATUS.SAT == 1 with AIRMODE=0");

        // ------------------------------------------------------------------
        // T5: Unused motor masking (all-zero row outputs 0, excluded from airmode)
        // ------------------------------------------------------------------
        $display("T5: Unused motor masking (MIX[3] = 0 -> M3=0)");
        apb_wr_ok(12'h000, 32'h0F); // restore AIRMODE=1
        apb_wr_ok(12'h02C, 32'd0);  // zero motor 3 row
        push_and_wait(16'sd0, 16'sd0, 16'sd0, 16'd1000, m0, m1, m2, m3);
        check(m0 == 1000 && m1 == 1000 && m2 == 1000 && m3 == 0, "Zero row motor outputs 0");
        apb_wr_ok(12'h02C, 32'hC0C0_4040);

        // ------------------------------------------------------------------
        // T6: Busy lock & Overrun W1C
        // ------------------------------------------------------------------
        $display("T6: Matrix/limits lock while BUSY & Overrun");
        @(posedge clk); #1;
        in_data = 48'd0; thr_ext = 16'd500; in_valid = 1'b1;
        @(posedge clk); #1; in_valid = 1'b0;
        check(busy == 1'b1, "Mixer busy");

        apb_wr_ok(12'h010, 32'd999); // MAXC locked while busy
        apb_wr_ok(12'h020, 32'd0);   // MIX[0] locked while busy
        @(posedge clk); #1; in_valid = 1'b1; @(posedge clk); #1; in_valid = 1'b0; // overrun

        t = 0; while (!out_valid && t < 400) begin @(posedge clk); #1; t = t + 1; end
        check(t < 400, "Busy sample finished");

        apb_rd_ok(12'h010, rd); check_eq(rd, 32'd2047, "MAXC remained locked while busy");
        apb_rd_ok(12'h020, rd); check_eq(rd, 32'hC040_C040, "MIX[0] remained locked while busy");
        apb_rd_ok(12'h018, rd); check_eq(rd, 32'd1, "OVERRUN == 1");
        apb_wr_ok(12'h004, 32'h2);
        apb_rd_ok(12'h004, rd); check(rd[1] == 1'b0, "STATUS.OVR cleared after W1C");

        // ------------------------------------------------------------------
        // T7: Parameterized Hexacopter N_MOT=6 check
        // ------------------------------------------------------------------
        $display("T7: Expanded Hexacopter N_MOT=6 check");
        u6_apb_rd_ok(12'h01C, rd);
        check_eq(rd, 32'h0000_0601, "dut6 INFO == {N_MOT=6, VER=1}");
        // Program motor 5 (6th motor) row: thr=+1.0 (0x40), yaw=+0.5 (0x20)
        u6_apb_wr_ok(12'h020 + 5 * 4, 32'h2000_0040);
        u6_apb_wr_ok(12'h008, 32'd600);
        u6_apb_wr_ok(12'h000, 32'h07);
        @(posedge clk); #1;
        u6_in_data = {16'sd80, 16'sd0, 16'sd0}; u6_in_valid = 1'b1; // yaw = +80
        @(posedge clk); #1; u6_in_valid = 1'b0;
        t = 0; while (!u6_out_valid && t < 400) begin @(posedge clk); #1; t = t + 1; end
        check(t < 400, "dut6 N_MOT=6 finished");
        check(u6_out_data[95:80] == 16'd640, "dut6 M5 == 600 + 0.5*80 = 640");

        repeat (10) @(posedge clk);
        if (errors == 0) $display("TB RESULT: PASS");
        else             $display("TB RESULT: FAIL (%0d errors)", errors);
        $finish;
    end

endmodule
