`timescale 1ns/1ps

module tb_nexa_position;

    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg         rst_n = 1'b0;
    reg         psel = 1'b0, penable = 1'b0, pwrite = 1'b0;
    reg  [11:0] paddr = 12'd0;
    reg  [31:0] pwdata = 32'd0;
    reg  [3:0]  pstrb = 4'hF;
    wire [31:0] prdata;
    wire        pready, pslverr;

    reg         state_valid = 1'b0;
    reg  [47:0] vel_i = 48'd0;
    reg  [47:0] pos_i = 48'd0;
    reg  [31:0] att_i = 32'd0;
    reg         rc_valid = 1'b0;
    reg  [95:0] rc_data = 96'd0;
    reg  [1:0]  fs_action = 2'd0;

    wire        out_valid;
    wire [47:0] rate_sp_o;
    wire [15:0] thr_o;
    wire [1:0]  mode_eff_o;
    wire        busy, irq;

    nexa_position #(
        .AXES(3), .RC_NCH(8), .RC_CHW(12), .HAS_Z_HOLD(1), .HAS_ATT_LOOP(1)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .psel(psel), .penable(penable), .pwrite(pwrite),
        .paddr(paddr), .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata), .pready(pready), .pslverr(pslverr),
        .state_valid_i(state_valid), .vel_i(vel_i), .pos_i(pos_i), .att_i(att_i),
        .rc_valid_i(rc_valid), .rc_data_i(rc_data), .fs_action_i(fs_action),
        .out_valid_o(out_valid), .rate_sp_o(rate_sp_o), .thr_o(thr_o),
        .mode_eff_o(mode_eff_o), .busy_o(busy), .irq_o(irq)
    );

    // Compact AXES=2, HAS_Z_HOLD=0, HAS_ATT_LOOP=0 verification instance
    reg         c_psel = 1'b0, c_penable = 1'b0, c_pwrite = 1'b0;
    reg  [11:0] c_paddr = 12'd0;
    reg  [31:0] c_pwdata = 32'd0;
    reg  [3:0]  c_pstrb = 4'hF;
    wire [31:0] c_prdata;
    wire        c_pready, c_pslverr;
    reg         c_state_valid = 1'b0;
    reg  [31:0] c_vel_i = 32'd0, c_pos_i = 32'd0, c_att_i = 32'd0;
    reg         c_rc_valid = 1'b0;
    reg  [47:0] c_rc_data = 48'd0;
    reg  [1:0]  c_fs_action = 2'd0;
    wire        c_out_valid, c_busy, c_irq;
    wire [47:0] c_rate_sp_o;
    wire [15:0] c_thr_o;
    wire [1:0]  c_mode_eff_o;

    nexa_position #(
        .AXES(2), .RC_NCH(4), .RC_CHW(12), .HAS_Z_HOLD(0), .HAS_ATT_LOOP(0)
    ) dut2 (
        .clk(clk), .rst_n(rst_n),
        .psel(c_psel), .penable(c_penable), .pwrite(c_pwrite),
        .paddr(c_paddr), .pwdata(c_pwdata), .pstrb(c_pstrb),
        .prdata(c_prdata), .pready(c_pready), .pslverr(c_pslverr),
        .state_valid_i(c_state_valid), .vel_i(c_vel_i), .pos_i(c_pos_i), .att_i(c_att_i),
        .rc_valid_i(c_rc_valid), .rc_data_i(c_rc_data), .fs_action_i(c_fs_action),
        .out_valid_o(c_out_valid), .rate_sp_o(c_rate_sp_o), .thr_o(c_thr_o),
        .mode_eff_o(c_mode_eff_o), .busy_o(c_busy), .irq_o(c_irq)
    );

    integer errors = 0;

    task check;
        input        cond;
        input [8*64-1:0] msg;
        begin
            if (cond !== 1'b1) begin
                $display("[%0t] FAIL: %0s", $time, msg);
                errors = errors + 1;
            end
        end
    endtask

    task check_eq;
        input [31:0] got, exp;
        input [8*64-1:0] msg;
        begin
            if (got !== exp) begin
                $display("[%0t] FAIL: %0s got=0x%08x exp=0x%08x", $time, msg, got, exp);
                errors = errors + 1;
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
            @(posedge clk); #1; penable = 1'b1;
            t = 0; while (!pready && t < 20) begin @(posedge clk); #1; t = t + 1; end
            err = pslverr;
            @(posedge clk); #1; psel = 1'b0; penable = 1'b0; pstrb = 4'hF;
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
            err = pslverr; d = prdata;
            @(posedge clk); #1; psel = 1'b0; penable = 1'b0;
        end
    endtask

    task apb_wr_ok;
        input [11:0] a;
        input [31:0] d;
        reg e;
        begin apb_wr(a, d, 4'hF, e); check(!e, "unexpected apb_wr PSLVERR"); end
    endtask

    task apb_rd_ok;
        input  [11:0] a;
        output [31:0] d;
        reg e;
        begin apb_rd(a, d, e); check(!e, "unexpected apb_rd PSLVERR"); end
    endtask

    task c_apb_wr_ok;
        input [11:0] a;
        input [31:0] d;
        integer t;
        begin
            @(posedge clk); #1;
            c_psel = 1'b1; c_penable = 1'b0; c_pwrite = 1'b1; c_paddr = a; c_pwdata = d; c_pstrb = 4'hF;
            @(posedge clk); #1; c_penable = 1'b1;
            t = 0; while (!c_pready && t < 20) begin @(posedge clk); #1; t = t + 1; end
            check(!c_pslverr, "dut2 apb_wr PSLVERR");
            @(posedge clk); #1; c_psel = 1'b0; c_penable = 1'b0;
        end
    endtask

    task c_apb_rd_ok;
        input [11:0] a;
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

    function [95:0] pack_rc8;
        input [11:0] c0, c1, c2, c3;
        begin
            pack_rc8 = {12'd1024, 12'd1024, 12'd1024, 12'd1024, c3, c2, c1, c0};
        end
    endfunction

    integer t;
    reg [31:0] rd;
    reg        err;
    reg signed [15:0] r_sp, p_sp, y_sp;

    initial begin
        repeat (6) @(posedge clk);
        rst_n = 1'b1;
        repeat (4) @(posedge clk);

        // ------------------------------------------------------------------
        // T1: APB defaults, INFO, PSLVERR, byte strobes
        // ------------------------------------------------------------------
        $display("T1: APB defaults, INFO, PSLVERR, byte strobes");
        apb_rd_ok(12'h000, rd); check_eq(rd, 32'h0000_0012, "CTRL default == FS_OVR_EN=1, HW_TRIG=1");
        apb_rd_ok(12'h010, rd); check_eq(rd, 32'h0023_0301, "INFO == {RCN=8, ATT=1, Z=1, AX=3, VER=1}");
        apb_wr(12'h008, 32'h1, 4'hF, err); check(err, "Write RO SAMPLES -> PSLVERR");
        apb_wr(12'h100, 32'h1, 4'hF, err); check(err, "Write RO RATE_SP[0] -> PSLVERR");
        apb_wr(12'h110, 32'h1, 4'hF, err); check(err, "Write RO THR_OUT -> PSLVERR");
        apb_rd(12'h04C, rd, err); check(err, "Read POS_SP[3] when AXES=3 -> PSLVERR");
        apb_rd(12'h002, rd, err); check(err, "Unaligned read -> PSLVERR");

        apb_wr_ok(12'h040, 32'h0000_0123);
        apb_wr(12'h040, 32'h0000_0077, 4'b0001, err); check(!err, "byte strb OK");
        apb_rd_ok(12'h040, rd); check_eq(rd, 32'h0000_0177, "POS_SP[0] byte strb updated LSB");
        apb_wr_ok(12'h040, 32'd0);

        // ------------------------------------------------------------------
        // T2: Disabled EN=0 stays idle & zeroed
        // ------------------------------------------------------------------
        $display("T2: Disabled EN=0");
        @(posedge clk); #1;
        rc_data = pack_rc8(12'd1400, 12'd1024, 12'd1200, 12'd1024); rc_valid = 1'b1;
        state_valid = 1'b1;
        @(posedge clk); #1; rc_valid = 1'b0; state_valid = 1'b0;
        repeat (10) @(posedge clk);
        check(!busy && thr_o == 16'd0 && rate_sp_o == 48'd0, "EN=0 stays idle & zero");

        // ------------------------------------------------------------------
        // T3: MANUAL mode (RC sticks deadband, scale, Attitude P, direct thr)
        // ------------------------------------------------------------------
        $display("T3: MANUAL mode RC deadband, scaling & Attitude P loop");
        // CTRL: EN=1, HW_TRIG=1, MODE=0(MANUAL), FS_OVR=1, IRQ_EN=1
        apb_wr_ok(12'h000, 32'h0000_0113);
        // CH_R=1024+4(within deadband=8)->0; CH_P=1024+208->db=+200*64/256=+50; CH_T=1350; CH_Y=1024-108->db=-100*128/256=-50
        @(posedge clk); #1;
        rc_data = pack_rc8(12'd1028, 12'd1232, 12'd1350, 12'd916); rc_valid = 1'b1;
        pos_i = 48'd0; vel_i = 48'd0; att_i = {16'sd10, 16'sd0}; state_valid = 1'b1;
        @(posedge clk); #1; rc_valid = 1'b0; state_valid = 1'b0;
        wait_done;
        r_sp = rate_sp_o[15:0]; p_sp = rate_sp_o[31:16]; y_sp = rate_sp_o[47:32];
        check(irq == 1'b1, "IRQ asserted after DONE");
        check(r_sp == 16'sd0, "Roll deadband suppressed tiny stick delta");
        check(p_sp == 16'sd40, "MANUAL pitch rate_sp = (50 - 10)*1.0 == 40");
        check(y_sp == -16'sd50, "MANUAL yaw rate_sp == -50");
        check(thr_o == 16'd1350, "MANUAL throttle passed RC CH2 directly");

        // ------------------------------------------------------------------
        // T4: ALT_HOLD closed-loop Z PD
        // ------------------------------------------------------------------
        $display("T4: ALT_HOLD closed-loop Z PD");
        apb_wr_ok(12'h004, 32'h0006);       // clear OVR/DONE
        apb_wr_ok(12'h048, 32'd1000);       // POS_SP[2] (Z) = 1000
        apb_wr_ok(12'h000, 32'h0000_0017);  // EN=1, HW_TRIG=1, MODE=1(ALT_HOLD), FS_OVR=1
        @(posedge clk); #1;
        rc_data = pack_rc8(12'd1024, 12'd1024, 12'd300, 12'd1024); rc_valid = 1'b1;
        // pz=800 (< sp 1000 -> err_z=+200 -> vz_sp=100; vz=0 -> err_vz=100 -> +100 -> thr=1100!)
        pos_i = {16'sd800, 16'sd0, 16'sd0}; vel_i = 48'd0; att_i = 32'd0; state_valid = 1'b1;
        @(posedge clk); #1; rc_valid = 1'b0; state_valid = 1'b0;
        wait_done;
        check(mode_eff_o == 2'd1, "mode_eff == ALT_HOLD");
        check(thr_o > 16'd1080 && thr_o < 16'd1120, "ALT_HOLD raised throttle above HOVER to climb");
        apb_rd_ok(12'h110, rd); check_eq(rd[15:0], thr_o, "APB THR_OUT matches thr_o");

        // ------------------------------------------------------------------
        // T5: POS_HOLD full XY pos->vel->tilt->rate loop
        // ------------------------------------------------------------------
        $display("T5: POS_HOLD XY outer loop & tilt polarity");
        apb_wr_ok(12'h040, 32'sd200);       // POS_SP[0] X = +200
        apb_wr_ok(12'h044, -16'sd200);      // POS_SP[1] Y = -200 (negative error -> positive roll)
        apb_wr_ok(12'h000, 32'h0000_001B);  // MODE=2 (POS_HOLD)
        @(posedge clk); #1;
        // pos=(0,0,1000), vel=(0,0,0), att=(0,0)
        // err_x=+200 -> vx_sp=+100 -> pitch_sp=+50 -> rate_sp_pitch=+50
        // err_y=-200 -> vy_sp=-100 -> -err_vy=+100 -> roll_sp=+50 -> rate_sp_roll=+50
        pos_i = {16'sd1000, 16'sd0, 16'sd0}; vel_i = 48'd0; att_i = 32'd0; state_valid = 1'b1;
        @(posedge clk); #1; state_valid = 1'b0;
        wait_done;
        r_sp = rate_sp_o[15:0]; p_sp = rate_sp_o[31:16];
        check(p_sp > 16'sd40 && p_sp < 16'sd60, "POS_HOLD +X error commanded +pitch");
        check(r_sp > 16'sd40 && r_sp < 16'sd60, "POS_HOLD -Y error commanded +roll");
        apb_rd_ok(12'h114, rd);
        check($signed(rd[15:0]) == 16'sd100 && $signed(rd[31:16]) == -16'sd100, "DBG_VSP matches vx_sp=+100, vy_sp=-100");

        // ------------------------------------------------------------------
        // T6: Failsafe overrides (HOLD auto-latch, LAND touchdown, KILL) + BUSY/OVR
        // ------------------------------------------------------------------
        $display("T6: Failsafe HOLD/LAND/KILL & BUSY/OVR lock");
        apb_wr_ok(12'h000, 32'h0000_0013);  // switch back to MODE=0 MANUAL, FS_OVR=1
        // Set current position =(333, -444, 555) and assert fs_action=HOLD (1)
        apb_wr_ok(12'h050, 32'sd333);
        apb_wr_ok(12'h054, -16'sd444);
        apb_wr_ok(12'h058, 32'sd555);
        @(posedge clk); #1; fs_action = 2'd1; // HOLD
        @(posedge clk); #1;
        check(mode_eff_o == 2'd2, "Failsafe HOLD forced mode_eff == POS_HOLD");
        apb_rd_ok(12'h040, rd); check_eq(rd[15:0], 16'sd333, "Failsafe HOLD auto-latched current X position");

        // Failsafe LAND: above H_LAND=50 (z=300) descends with reduced thr, then below H_LAND (z=20) cuts thr=0
        fs_action = 2'd2; // LAND
        apb_wr_ok(12'h058, 32'sd300);
        apb_wr_ok(12'h068, 32'sd0); // vz=0 while target=-100 -> thr < thr_hover
        apb_wr_ok(12'h000, 32'h0000_0053); // SW STEP
        wait_done;
        check(thr_o < 16'd1000 && thr_o > 16'd800, "LAND above H_LAND commands controlled descent thrust");
        apb_wr_ok(12'h058, 32'sd20); // below H_LAND=50 -> touchdown cut
        apb_wr_ok(12'h000, 32'h0000_0053); // SW STEP
        wait_done;
        apb_rd_ok(12'h004, rd);
        check(rd[7] == 1'b1 && thr_o == 16'd0, "LAND touchdown set STATUS.LANDED & thr_o=0");

        // Busy lock + OVERRUN check
        fs_action = 2'd0;
        apb_wr_ok(12'h004, 32'h0006); // clear OVR/DONE
        apb_wr_ok(12'h000, 32'h0000_005B); // MODE=2, STEP=1
        @(posedge clk); #1;
        check(busy == 1'b1, "Position controller busy after STEP");
        apb_wr_ok(12'h014, 32'h0100_0100); // attempt CFG_LIM write while BUSY
        apb_wr_ok(12'h000, 32'h0000_005B); // second STEP while BUSY -> OVERRUN
        wait_done;
        apb_rd_ok(12'h014, rd); check_eq(rd, 32'h07D0_0200, "CFG_LIM locked while BUSY");
        apb_rd_ok(12'h00C, rd); check_eq(rd, 32'd1, "OVERRUN == 1");

        // Failsafe KILL immediately zeros outputs
        @(posedge clk); #1; fs_action = 2'd3;
        repeat (2) @(posedge clk);
        check(thr_o == 16'd0 && rate_sp_o == 48'd0, "Failsafe KILL zeroed outputs");
        fs_action = 2'd0;

        // ------------------------------------------------------------------
        // T7: Compact instance (AXES=2, HAS_Z_HOLD=0, HAS_ATT_LOOP=0)
        // ------------------------------------------------------------------
        $display("T7: Compact AXES=2, HAS_Z_HOLD=0, HAS_ATT_LOOP=0 check");
        c_apb_rd_ok(12'h010, rd);
        check_eq(rd, 32'h0010_0201, "dut2 INFO == {RCN=4, ATT=0, Z=0, AX=2, VER=1}");
        c_apb_wr_ok(12'h000, 32'h0000_0013); // EN=1, HW_TRIG=1, MANUAL
        @(posedge clk); #1;
        c_rc_data = {12'd1024, 12'd1450, 12'd1224, 12'd824}; c_rc_valid = 1'b1;
        c_pos_i = 32'd0; c_vel_i = 32'd0; c_att_i = {16'sd300, 16'sd300}; c_state_valid = 1'b1;
        @(posedge clk); #1; c_rc_valid = 1'b0; c_state_valid = 1'b0;
        t = 0; while (!c_out_valid && t < 300) begin @(posedge clk); #1; t = t + 1; end
        check(t < 300, "dut2 finished");
        check($signed(c_rate_sp_o[15:0]) < -16'sd40 && $signed(c_rate_sp_o[31:16]) > 16'sd40 && c_thr_o == 16'd1450,
              "dut2 bypasses ATT_LOOP & passes RC throttle");

        repeat (10) @(posedge clk);
        if (errors == 0) $display("TB RESULT: PASS");
        else             $display("TB RESULT: FAIL (%0d errors)", errors);
        $finish;
    end

endmodule
