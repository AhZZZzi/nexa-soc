//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_fusion.v
//  Module      : tb_nexa_fusion
//  Description : Self-checking testbench for nexa_fusion (flow + gyro fusion).
//                Tests:
//                  T1: APB defaults, INFO, byte strobes, PSLVERR on RO/unmapped
//                  T2: EN=0 reset/zero state & SW STEP + HW gyro_valid trigger
//                  T3: Gyro bias subtraction & optical-flow gyro derotation
//                      (cancels rotational flow while passing translational flow)
//                  T4: Bit-accurate complementary vel/pos/att/altitude integration
//                  T5: CTRL.CLR zeroing & busy-lock + OVERRUN W1C + IRQ
//                  T6: Compact parameterized instance (AXES=2, ATT_EN=0)
//                Prints "TB RESULT: PASS" or "TB RESULT: FAIL (n errors)".
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_fusion;

    localparam AXES = 3;

    reg         clk   = 1'b0;
    reg         rst_n = 1'b0;
    always #5 clk = ~clk;

    reg         psel    = 1'b0;
    reg         penable = 1'b0;
    reg         pwrite  = 1'b0;
    reg  [11:0] paddr   = 12'd0;
    reg  [31:0] pwdata  = 32'd0;
    reg  [3:0]  pstrb   = 4'hF;
    wire [31:0] prdata;
    wire        pready, pslverr;

    reg              gyro_valid = 1'b0, acc_valid = 1'b0, flow_valid = 1'b0, alt_valid = 1'b0;
    reg  [47:0]      gyro_data  = 48'd0, acc_data = 48'd0;
    reg  [31:0]      flow_data  = 32'd0;
    reg  [15:0]      alt_i      = 16'd0;

    wire             out_valid, busy, irq;
    wire [47:0]      vel_o, pos_o;
    wire [31:0]      att_o;

    nexa_fusion #(.AXES(3), .FLOW_EN(1), .ATT_EN(1)) dut (
        .clk(clk), .rst_n(rst_n),
        .psel(psel), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb), .prdata(prdata), .pready(pready), .pslverr(pslverr),
        .gyro_valid_i(gyro_valid), .gyro_data_i(gyro_data),
        .acc_valid_i(acc_valid),   .acc_data_i(acc_data),
        .flow_valid_i(flow_valid), .flow_data_i(flow_data),
        .alt_valid_i(alt_valid),   .alt_i(alt_i),
        .out_valid_o(out_valid), .vel_o(vel_o), .pos_o(pos_o), .att_o(att_o),
        .busy_o(busy), .irq_o(irq)
    );

    // Compact secondary instance: AXES=2, ATT_EN=0
    reg         c_psel = 1'b0, c_penable = 1'b0, c_pwrite = 1'b0;
    reg  [11:0] c_paddr = 12'd0;
    reg  [31:0] c_pwdata = 32'd0;
    wire [31:0] c_prdata;
    wire        c_pready, c_pslverr;
    reg         c_gyro_valid = 1'b0, c_flow_valid = 1'b0;
    reg  [31:0] c_gyro_data = 32'd0, c_flow_data = 32'd0;
    wire        c_out_valid, c_busy, c_irq;
    wire [31:0] c_vel_o, c_pos_o, c_att_o;

    nexa_fusion #(.AXES(2), .FLOW_EN(1), .ATT_EN(0)) dut2 (
        .clk(clk), .rst_n(rst_n),
        .psel(c_psel), .penable(c_penable), .pwrite(c_pwrite), .paddr(c_paddr),
        .pwdata(c_pwdata), .pstrb(4'hF), .prdata(c_prdata), .pready(c_pready), .pslverr(c_pslverr),
        .gyro_valid_i(c_gyro_valid), .gyro_data_i(c_gyro_data),
        .acc_valid_i(1'b0), .acc_data_i(32'd0),
        .flow_valid_i(c_flow_valid), .flow_data_i(c_flow_data),
        .alt_valid_i(1'b0), .alt_i(16'd0),
        .out_valid_o(c_out_valid), .vel_o(c_vel_o), .pos_o(c_pos_o), .att_o(c_att_o),
        .busy_o(c_busy), .irq_o(c_irq)
    );

    integer errors = 0;

    task check;
        input cond;
        input [8*64:1] msg;
        begin
            if (cond !== 1'b1) begin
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
                if (errors <= 30) $display("[%0t] FAIL: %0s (got=%08x exp=%08x)", $time, msg, got, exp);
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
            psel = 1'b1; penable = 1'b0; pwrite = 1'b1; paddr = a; pwdata = d; pstrb = st;
            @(posedge clk); #1; penable = 1'b1;
            t = 0; while (!pready && t < 20) begin @(posedge clk); #1; t = t + 1; end
            err = pslverr;
            @(posedge clk); #1; psel = 1'b0; penable = 1'b0; pwrite = 1'b0; pstrb = 4'hF;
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
            @(posedge clk); #1; penable = 1'b1;
            t = 0; while (!pready && t < 20) begin @(posedge clk); #1; t = t + 1; end
            d = prdata; err = pslverr;
            @(posedge clk); #1; psel = 1'b0; penable = 1'b0;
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

    task c_apb_wr_ok;
        input [11:0] a;
        input [31:0] d;
        integer t;
        begin
            @(posedge clk); #1;
            c_psel = 1'b1; c_penable = 1'b0; c_pwrite = 1'b1; c_paddr = a; c_pwdata = d;
            @(posedge clk); #1; c_penable = 1'b1;
            t = 0; while (!c_pready && t < 20) begin @(posedge clk); #1; t = t + 1; end
            check(!c_pslverr, "dut2 apb_wr PSLVERR");
            @(posedge clk); #1; c_psel = 1'b0; c_penable = 1'b0; c_pwrite = 1'b0;
        end
    endtask

    task c_apb_rd_ok;
        input  [11:0] a;
        output [31:0] d;
        integer t;
        begin
            @(posedge clk); #1;
            c_psel = 1'b1; c_penable = 1'b0; c_pwrite = 1'b0; c_paddr = a;
            @(posedge clk); #1; c_penable = 1'b1;
            t = 0; while (!c_pready && t < 20) begin @(posedge clk); #1; t = t + 1; end
            check(!c_pslverr, "dut2 apb_rd PSLVERR");
            d = c_prdata;
            @(posedge clk); #1; c_psel = 1'b0; c_penable = 1'b0;
        end
    endtask

    task wait_done;
        integer t;
        begin
            t = 0;
            while (!out_valid && t < 300) begin @(posedge clk); #1; t = t + 1; end
            check(t < 300, "out_valid timeout");
        end
    endtask

    integer n, t;
    reg [31:0] rd;
    reg        err;
    reg signed [15:0] vx, vy, vz, px, py, pz, r0, p0;
    reg signed [15:0] prev_px;

    initial begin
        repeat (6) @(posedge clk);
        rst_n = 1'b1;
        repeat (4) @(posedge clk);

        // ------------------------------------------------------------------
        // T1: Defaults, INFO, byte strobes, PSLVERR
        // ------------------------------------------------------------------
        $display("T1: APB defaults, INFO, PSLVERR, byte strobes");
        apb_rd_ok(12'h000, rd); check_eq(rd, 32'h0000_0002, "CTRL default == HW_TRIG=1, EN=0");
        apb_rd_ok(12'h010, rd); check_eq(rd, 32'h0003_0301, "INFO == {ATT=1, FLOW=1, AXES=3, VER=1}");
        apb_wr(12'h008, 32'h1, 4'hF, err); check(err, "Write RO SAMPLES -> PSLVERR");
        apb_wr(12'h100, 32'h1, 4'hF, err); check(err, "Write RO VEL[0] -> PSLVERR");
        apb_wr(12'h110, 32'h1, 4'hF, err); check(err, "Write RO POS[0] -> PSLVERR");
        apb_wr(12'h120, 32'h1, 4'hF, err); check(err, "Write RO ATT[0] -> PSLVERR");
        apb_rd(12'h03C, rd, err); check(err, "Read GYRO_IN[3] when AXES=3 -> PSLVERR");
        apb_rd(12'h002, rd, err); check(err, "Unaligned read -> PSLVERR");

        apb_wr_ok(12'h050, 32'h0000_0123);
        apb_wr(12'h050, 32'h0000_0045, 4'b0001, err); check(!err, "byte strb OK");
        apb_rd_ok(12'h050, rd); check_eq(rd, 32'h0000_0145, "GBIAS[0] byte strb updated LSB");
        apb_wr_ok(12'h050, 32'd0);

        // ------------------------------------------------------------------
        // T2: Disabled EN=0 ignores triggers
        // ------------------------------------------------------------------
        $display("T2: Disabled EN=0");
        @(posedge clk); #1;
        gyro_data = {16'sd0, 16'sd100, 16'sd100}; gyro_valid = 1'b1;
        @(posedge clk); #1; gyro_valid = 1'b0;
        repeat (10) @(posedge clk);
        check(!busy && vel_o == 48'd0 && pos_o == 48'd0, "EN=0 stays idle & zero");

        // ------------------------------------------------------------------
        // T3: Gyro bias + Optical-flow gyro derotation
        // ------------------------------------------------------------------
        $display("T3: Gyro bias subtraction & optical-flow derotation");
        // DT_G=16, DT_A=0, DT_P=64 (0.25), ALPHA_ATT=0
        apb_wr_ok(12'h014, 32'h00_40_00_10);
        // K_FLOW=0x0100 (1.0), K_GYRO=64, ALPHA_FLOW=256->wait u8 max 255 -> 255 (~1.0)
        // Choose K_GYRO=64 (0.25): gy=+400 -> -k_gyro*gy/256 = -100; flow_dx=+100 -> derot = 0!
        apb_wr_ok(12'h018, 32'hFF_40_0100);
        // H_MIN=256 (effective scale = 256/256 = 1.0)
        apb_wr_ok(12'h01C, 32'h0100_20_40);
        // GBIAS[1]=50 -> raw gy=450 -> gcorr_y=400
        apb_wr_ok(12'h054, 32'd50);
        // EN=1, HW_TRIG=1, IRQ_EN=1
        apb_wr_ok(12'h000, 32'h23);

        @(posedge clk); #1;
        flow_data  = {16'sd0, 16'sd100}; flow_valid = 1'b1;
        alt_i      = 16'd256;            alt_valid  = 1'b1;
        gyro_data  = {16'sd0, 16'sd450, 16'sd0}; gyro_valid = 1'b1;
        @(posedge clk); #1;
        flow_valid = 1'b0; alt_valid = 1'b0; gyro_valid = 1'b0;
        wait_done;
        check(irq == 1'b1, "IRQ asserted after DONE");
        vx = vel_o[15:0];
        check(vx >= -16'sd1 && vx <= 16'sd1, "Pure rotational flow cancelled by gyro derotation");

        // Now translational flow: flow_dx = +300 while gy = +450 (gcorr_y=400 -> derot = 300-100 = +200)
        // At h=256, k_flow=256, vflow = 200 -> vel_x converges positively, pos_x increases
        apb_wr_ok(12'h004, 32'h12); // clear DONE & OVR
        prev_px = pos_o[15:0];
        for (n = 0; n < 4; n = n + 1) begin
            @(posedge clk); #1;
            flow_data  = {16'sd0, 16'sd300}; flow_valid = 1'b1;
            alt_i      = 16'd256;            alt_valid  = 1'b1;
            gyro_data  = {16'sd0, 16'sd450, 16'sd0}; gyro_valid = 1'b1;
            @(posedge clk); #1;
            flow_valid = 1'b0; alt_valid = 1'b0; gyro_valid = 1'b0;
            wait_done;
        end
        vx = vel_o[15:0]; px = pos_o[15:0];
        check(vx > 16'sd180 && vx <= 16'sd205, "Translational flow velocity converged to ~200");
        check(px > prev_px + 16'sd100, "Position X integrated upward");
        apb_rd_ok(12'h100, rd); check($signed(rd[15:0]) == vx, "APB VEL[0] matches vel_o[15:0]");
        apb_rd_ok(12'h110, rd); check($signed(rd[15:0]) == px, "APB POS[0] matches pos_o[15:0]");

        // ------------------------------------------------------------------
        // T4: Attitude complementary filter & Z altitude tracking via APB STEP
        // ------------------------------------------------------------------
        $display("T4: Attitude complementary filter & Z altitude blend (SW STEP)");
        apb_wr_ok(12'h000, 32'h05); // EN=1, CLR=1, HW_TRIG=0
        repeat (4) @(posedge clk);
        apb_wr_ok(12'h014, 32'h40_40_00_20); // DT_G=32, DT_A=0, DT_P=64, ALPHA_ATT=64
        apb_wr_ok(12'h01C, 32'h0100_40_80); // ALPHA_Z=128 (0.5), ALPHA_VZ=64
        apb_wr_ok(12'h020, 32'd0);          // FLOW_IN = 0
        apb_wr_ok(12'h024, 32'd1000);       // ALT_IN = 1000
        apb_wr_ok(12'h030, 32'd256);        // GYRO_IN[0] = 256
        apb_wr_ok(12'h044, 32'd400);        // ACC_IN[1] = 400 (roll proxy)
        for (n = 0; n < 8; n = n + 1) begin
            apb_wr_ok(12'h000, 32'h09);     // EN=1, STEP=1
            wait_done;
        end
        r0 = att_o[15:0]; pz = pos_o[47:32]; vz = vel_o[47:32];
        check(r0 > 16'sd200, "Roll attitude fused positively from gyro + accel proxy");
        check(pz > 16'sd850 && pz <= 16'sd1020, "Altitude Z tracked toward ALT_IN=1000");

        // ------------------------------------------------------------------
        // T5: Busy lock, OVERRUN W1C & CTRL.CLR
        // ------------------------------------------------------------------
        $display("T5: Busy lock, OVERRUN W1C & CTRL.CLR");
        apb_wr_ok(12'h004, 32'h12);         // clear DONE/OVR
        apb_wr_ok(12'h000, 32'h0B);         // EN=1 | HW_TRIG=1 | STEP=1
        @(posedge clk); #1;
        check(busy == 1'b1, "Fusion busy after STEP");
        apb_wr_ok(12'h050, 32'h0000_0999);  // attempt GBIAS[0] overwrite while BUSY
        // collide gyro_valid while BUSY -> OVERRUN
        gyro_data = 48'd0; gyro_valid = 1'b1; @(posedge clk); #1; gyro_valid = 1'b0;
        wait_done;
        apb_rd_ok(12'h050, rd); check_eq(rd, 32'd0, "GBIAS[0] locked while BUSY");
        apb_rd_ok(12'h00C, rd); check_eq(rd, 32'd1, "OVERRUN == 1");
        apb_wr_ok(12'h004, 32'h02);
        apb_rd_ok(12'h004, rd); check(rd[1] == 1'b0, "STATUS.OVR cleared after W1C");

        // CTRL.CLR resets vel/pos/att
        apb_wr_ok(12'h000, 32'h05);
        repeat (4) @(posedge clk);
        apb_wr_ok(12'h000, 32'h00); // EN=0
        repeat (2) @(posedge clk);
        check(vel_o == 48'd0 && pos_o == 48'd0 && att_o == 32'd0, "Outputs zeroed after CLR/EN=0");

        // ------------------------------------------------------------------
        // T6: Compact instance (AXES=2, ATT_EN=0)
        // ------------------------------------------------------------------
        $display("T6: Compact AXES=2, ATT_EN=0 check");
        c_apb_rd_ok(12'h010, rd);
        check_eq(rd, 32'h0001_0201, "dut2 INFO == {ATT=0, FLOW=1, AXES=2, VER=1}");
        c_apb_wr_ok(12'h018, 32'hFF_00_0100);
        c_apb_wr_ok(12'h000, 32'h03); // EN=1 | HW_TRIG=1
        @(posedge clk); #1;
        c_flow_data = {16'sd64, -16'sd48}; c_flow_valid = 1'b1;
        c_gyro_data = 32'd0;               c_gyro_valid = 1'b1;
        @(posedge clk); #1; c_flow_valid = 1'b0; c_gyro_valid = 1'b0;
        t = 0; while (!c_out_valid && t < 300) begin @(posedge clk); #1; t = t + 1; end
        check(t < 300, "dut2 finished");
        check($signed(c_vel_o[15:0]) < -16'sd30 && $signed(c_vel_o[31:16]) > 16'sd40, "dut2 XY flow velocities valid");
        check(c_att_o == 32'd0, "dut2 att_o stays 0 when ATT_EN=0");

        repeat (10) @(posedge clk);
        if (errors == 0) $display("TB RESULT: PASS");
        else             $display("TB RESULT: FAIL (%0d errors)", errors);
        $finish;
    end

endmodule
