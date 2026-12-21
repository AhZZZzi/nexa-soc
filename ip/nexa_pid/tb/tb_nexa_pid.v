//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_pid.v
//  Module      : tb_nexa_pid
//  Description : Self-checking testbench for nexa_pid.
//                Tests:
//                  T1: APB reset defaults, INFO, RO/unmapped PSLVERR, strobes
//                  T2: Disabled mode (EN=0 -> zeros & state clear)
//                  T3: Bit-accurate PID + FF + D-LPF across 3 axes vs fixed-pt
//                      reference model (both internal SP & SP_EXT=1)
//                  T4: Conditional anti-windup (output saturation + IHOLD + ICLR)
//                  T5: Gains/limits locked while BUSY
//                  T6: Overrun detection, OVERRUN counter, STATUS.OVR W1C
//                  T7: Parameterized AXES=5 expanded instance sanity check
//                Prints "TB RESULT: PASS" or "TB RESULT: FAIL (n errors)".
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_pid;

    localparam AXES = 3;

    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    // Primary DUT (AXES=3)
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
    reg  [AXES*16-1:0] sp_ext  = {AXES*16{1'b0}};
    reg               ihold    = 1'b0;
    reg               iclr     = 1'b0;
    wire              out_valid;
    wire [AXES*16-1:0] out_data;
    wire              busy;

    nexa_pid #(.AXES(AXES)) dut (
        .clk(clk), .rst_n(rst_n),
        .psel(psel), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb), .prdata(prdata), .pready(pready), .pslverr(pslverr),
        .in_valid_i(in_valid), .in_data_i(in_data), .sp_ext_i(sp_ext),
        .ihold_i(ihold), .iclr_i(iclr),
        .out_valid_o(out_valid), .out_data_o(out_data), .busy_o(busy)
    );

    // Secondary expanded DUT (AXES=5)
    reg         u5_psel = 1'b0, u5_penable = 1'b0, u5_pwrite = 1'b0;
    reg  [11:0] u5_paddr = 12'd0;
    reg  [31:0] u5_pwdata = 32'd0;
    wire [31:0] u5_prdata;
    wire        u5_pready, u5_pslverr;
    reg         u5_in_valid = 1'b0;
    reg  [79:0] u5_in_data = 80'd0, u5_sp_ext = 80'd0;
    wire        u5_out_valid, u5_busy;
    wire [79:0] u5_out_data;

    nexa_pid #(.AXES(5)) dut5 (
        .clk(clk), .rst_n(rst_n),
        .psel(u5_psel), .penable(u5_penable), .pwrite(u5_pwrite), .paddr(u5_paddr),
        .pwdata(u5_pwdata), .pstrb(4'hF), .prdata(u5_prdata), .pready(u5_pready), .pslverr(u5_pslverr),
        .in_valid_i(u5_in_valid), .in_data_i(u5_in_data), .sp_ext_i(u5_sp_ext),
        .ihold_i(1'b0), .iclr_i(1'b0),
        .out_valid_o(u5_out_valid), .out_data_o(u5_out_data), .busy_o(u5_busy)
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

    function [11:0] ax_addr;
        input integer a;
        input integer off;
        begin
            ax_addr = 12'h020 + (a << 5) + off;
        end
    endfunction

    //--------------------------------------------------------------------------
    // Bit-accurate PID reference model
    //--------------------------------------------------------------------------
    reg signed [15:0] ref_kp [0:AXES-1], ref_ki [0:AXES-1], ref_kd [0:AXES-1], ref_kff [0:AXES-1];
    reg        [7:0]  ref_dal [0:AXES-1];
    reg        [15:0] ref_ilim [0:AXES-1], ref_olim [0:AXES-1];
    reg signed [31:0] ref_integ [0:AXES-1], ref_df [0:AXES-1];
    reg signed [15:0] ref_pmeas [0:AXES-1], ref_psp [0:AXES-1];
    reg [AXES-1:0]    ref_init;

    function signed [31:0] ref_clamp;
        input signed [31:0] v;
        input        [15:0] lim;
        reg signed [31:0] l;
        begin
            l = {16'd0, lim};
            if (v > l)       ref_clamp = l;
            else if (v < -l) ref_clamp = -l;
            else             ref_clamp = v;
        end
    endfunction

    task ref_step;
        input  signed [15:0] m0, m1, m2;
        input  signed [15:0] s0, s1, s2;
        input                ih, ic;
        output signed [15:0] o0, o1, o2;
        output [AXES-1:0]    osat_flags;
        integer a;
        reg signed [15:0] m, s;
        reg signed [16:0] err, dm, dsp;
        reg signed [31:0] dfe, ieff, p, iinc, draw, ddel, dnew, ff, icnd, oraw, osat;
        reg signed [47:0] mul_res;
        reg               sat, push;
        begin
            osat_flags = {AXES{1'b0}};
            for (a = 0; a < AXES; a = a + 1) begin
                m = (a == 0) ? m0 : ((a == 1) ? m1 : m2);
                s = (a == 0) ? s0 : ((a == 1) ? s1 : s2);
                err = {s[15], s} - {m[15], m};
                if (ref_init[a] || ic) begin
                    dm   = 17'sd0;
                    dsp  = 17'sd0;
                    dfe  = 32'sd0;
                    ieff = ic ? 32'sd0 : ref_integ[a];
                end else begin
                    dm   = {ref_pmeas[a][15], ref_pmeas[a]} - {m[15], m};
                    dsp  = {s[15], s} - {ref_psp[a][15], ref_psp[a]};
                    dfe  = ref_df[a];
                    ieff = ref_integ[a];
                end
                mul_res = $signed({{32{ref_kp[a][15]}}, ref_kp[a]}) * $signed({{31{err[16]}}, err});
                p = mul_res >>> 8;
                mul_res = $signed({{32{ref_ki[a][15]}}, ref_ki[a]}) * $signed({{31{err[16]}}, err});
                iinc = mul_res >>> 8;
                mul_res = $signed({{32{ref_kd[a][15]}}, ref_kd[a]}) * $signed({{31{dm[16]}}, dm});
                draw = mul_res >>> 8;
                begin : d_blk
                    reg signed [32:0] dsub;
                    reg signed [25:0] d26;
                    dsub = {draw[31], draw} - {dfe[31], dfe};
                    d26  = dsub[25:0];
                    mul_res = $signed({{22{d26[25]}}, d26}) * $signed({40'd0, ref_dal[a]});
                    ddel = mul_res >>> 8;
                end
                mul_res = $signed({{32{ref_kff[a][15]}}, ref_kff[a]}) * $signed({{31{dsp[16]}}, dsp});
                ff   = mul_res >>> 8;

                icnd = ref_clamp(ieff + iinc, ref_ilim[a]);
                dnew = dfe + ddel;
                oraw = p + icnd + dnew + ff;
                osat = ref_clamp(oraw, {1'b0, ref_olim[a][14:0]});
                sat  = (oraw != osat);
                push = sat && (err != 17'sd0) && ((oraw > 0) == (err > 0));

                osat_flags[a] = sat;
                ref_integ[a]  = (ih || push) ? ieff : icnd;
                ref_df[a]     = dnew;
                ref_pmeas[a]  = m;
                ref_psp[a]    = s;
                ref_init[a]   = 1'b0;
                if (a == 0)      o0 = osat[15:0];
                else if (a == 1) o1 = osat[15:0];
                else             o2 = osat[15:0];
            end
        end
    endtask

    task push_and_wait;
        input  signed [15:0] m0, m1, m2;
        input  signed [15:0] se0, se1, se2;
        output signed [15:0] y0, y1, y2;
        integer t;
        begin
            @(posedge clk); #1;
            in_data  = {m2, m1, m0};
            sp_ext   = {se2, se1, se0};
            in_valid = 1'b1;
            @(posedge clk); #1;
            in_valid = 1'b0;
            t = 0;
            while (!out_valid && t < 400) begin @(posedge clk); #1; t = t + 1; end
            check(t < 400, "out_valid timeout");
            y0 = out_data[15:0];
            y1 = out_data[31:16];
            y2 = out_data[47:32];
        end
    endtask

    task u5_apb_wr_ok;
        input [11:0] a;
        input [31:0] d;
        integer t;
        begin
            @(posedge clk); #1;
            u5_psel = 1'b1; u5_penable = 1'b0; u5_pwrite = 1'b1; u5_paddr = a; u5_pwdata = d;
            @(posedge clk); #1;
            u5_penable = 1'b1;
            t = 0; while (!u5_pready && t < 20) begin @(posedge clk); #1; t = t + 1; end
            check(!u5_pslverr, "u5 apb_wr PSLVERR");
            @(posedge clk); #1;
            u5_psel = 1'b0; u5_penable = 1'b0; u5_pwrite = 1'b0;
        end
    endtask

    task u5_apb_rd_ok;
        input  [11:0] a;
        output [31:0] d;
        integer t;
        begin
            @(posedge clk); #1;
            u5_psel = 1'b1; u5_penable = 1'b0; u5_pwrite = 1'b0; u5_paddr = a;
            @(posedge clk); #1;
            u5_penable = 1'b1;
            t = 0; while (!u5_pready && t < 20) begin @(posedge clk); #1; t = t + 1; end
            check(!u5_pslverr, "u5 apb_rd PSLVERR");
            d = u5_prdata;
            @(posedge clk); #1;
            u5_psel = 1'b0; u5_penable = 1'b0;
        end
    endtask

    //--------------------------------------------------------------------------
    // Test sequence
    //--------------------------------------------------------------------------
    integer a, n, t;
    reg [31:0] rd;
    reg        err;
    reg [AXES-1:0] esat;
    reg signed [15:0] y0, y1, y2, e0, e1, e2, m0, m1, m2, s0, s1, s2;

    initial begin
        for (a = 0; a < AXES; a = a + 1) begin
            ref_kp[a] = 0; ref_ki[a] = 0; ref_kd[a] = 0; ref_kff[a] = 0;
            ref_dal[a] = 8'd255; ref_ilim[a] = 16'd500; ref_olim[a] = 16'd1000;
            ref_integ[a] = 0; ref_df[a] = 0; ref_pmeas[a] = 0; ref_psp[a] = 0;
        end
        ref_init = {AXES{1'b1}};

        repeat (6) @(posedge clk);
        rst_n = 1'b1;
        repeat (4) @(posedge clk);

        // ------------------------------------------------------------------
        // T1: APB defaults, INFO, PSLVERR, byte strobes
        // ------------------------------------------------------------------
        $display("T1: APB defaults, INFO, PSLVERR, byte strobes");
        apb_rd_ok(12'h000, rd); check_eq(rd, 32'd0, "CTRL == 0");
        apb_rd_ok(12'h004, rd); check_eq(rd, 32'd0, "STATUS == 0");
        apb_rd_ok(12'h120, rd); check_eq(rd, 32'h0000_0301, "INFO == {AXES=3, VER=1}");
        apb_rd_ok(ax_addr(0, 12'h10), rd); check_eq(rd, 32'd255,  "Default DALPHA == 255");
        apb_rd_ok(ax_addr(1, 12'h14), rd); check_eq(rd, 32'd500,  "Default ILIM == 500");
        apb_rd_ok(ax_addr(2, 12'h18), rd); check_eq(rd, 32'd1000, "Default OLIM == 1000");

        apb_wr(12'h008, 32'h1, 4'hF, err); check(err, "Write RO SAMPLES -> PSLVERR");
        apb_wr(12'h100, 32'h1, 4'hF, err); check(err, "Write RO OUT[0] -> PSLVERR");
        apb_wr(12'h110, 32'h1, 4'hF, err); check(err, "Write RO INTEG[0] -> PSLVERR");
        apb_wr(12'h120, 32'h1, 4'hF, err); check(err, "Write RO INFO -> PSLVERR");
        apb_rd(12'h01C, rd, err); check(err, "Read SP[3] when AXES=3 -> PSLVERR");
        apb_rd(ax_addr(0, 12'h1C), rd, err); check(err, "Read unmapped +0x1C -> PSLVERR");

        apb_wr_ok(ax_addr(0, 12'h00), 32'h0000_0234);
        apb_wr(ax_addr(0, 12'h00), 32'h0000_0056, 4'b0001, err); check(!err, "byte strb OK");
        apb_rd_ok(ax_addr(0, 12'h00), rd); check_eq(rd, 32'h0000_0256, "byte strb updated LSB only");

        // ------------------------------------------------------------------
        // T2: Disabled mode (EN=0 -> zeros immediately)
        // ------------------------------------------------------------------
        $display("T2: Disabled mode (EN=0)");
        push_and_wait(16'sd500, -16'sd400, 16'sd300, 16'sd0, 16'sd0, 16'sd0, y0, y1, y2);
        check(!busy && y0 == 0 && y1 == 0 && y2 == 0, "Disabled answers 0 immediately");

        // ------------------------------------------------------------------
        // T3: Bit-accurate PID + FF + D-LPF (internal SP + SP_EXT)
        // ------------------------------------------------------------------
        $display("T3: Bit-accurate PID + FF + D-LPF across 3 axes");
        // Axis 0: Kp=1.5 (0x0180), Ki=0.5 (0x0080), Kd=0.25 (0x0040), Kff=0.5 (0x0080), DAL=128, ILIM=400, OLIM=1500
        ref_kp[0]=16'sh0180; ref_ki[0]=16'sh0080; ref_kd[0]=16'sh0040; ref_kff[0]=16'sh0080;
        ref_dal[0]=8'd128;   ref_ilim[0]=16'd400; ref_olim[0]=16'd1500;
        // Axis 1: Kp=2.0 (0x0200), Ki=1.0 (0x0100), Kd=0.5 (0x0080), Kff=-0.25 (-64), DAL=200, ILIM=300, OLIM=800
        ref_kp[1]=16'sh0200; ref_ki[1]=16'sh0100; ref_kd[1]=16'sh0080; ref_kff[1]=-16'sd64;
        ref_dal[1]=8'd200;   ref_ilim[1]=16'd300; ref_olim[1]=16'd800;
        // Axis 2: Kp=1.0 (0x0100), Ki=0.25 (0x0040), Kd=0.0, Kff=0.0, ILIM=200, OLIM=500
        ref_kp[2]=16'sh0100; ref_ki[2]=16'sh0040; ref_kd[2]=16'sd0;    ref_kff[2]=16'sd0;
        ref_dal[2]=8'd255;   ref_ilim[2]=16'd200; ref_olim[2]=16'd500;

        for (a = 0; a < AXES; a = a + 1) begin
            apb_wr_ok(ax_addr(a, 12'h00), {{16{ref_kp[a][15]}},  ref_kp[a]});
            apb_wr_ok(ax_addr(a, 12'h04), {{16{ref_ki[a][15]}},  ref_ki[a]});
            apb_wr_ok(ax_addr(a, 12'h08), {{16{ref_kd[a][15]}},  ref_kd[a]});
            apb_wr_ok(ax_addr(a, 12'h0C), {{16{ref_kff[a][15]}}, ref_kff[a]});
            apb_wr_ok(ax_addr(a, 12'h10), {24'd0, ref_dal[a]});
            apb_wr_ok(ax_addr(a, 12'h14), {16'd0, ref_ilim[a]});
            apb_wr_ok(ax_addr(a, 12'h18), {16'd0, ref_olim[a]});
        end

        // Enable EN=1, SP_EXT=0, write SP[0..2]
        apb_wr_ok(12'h010, 32'd200);
        apb_wr_ok(12'h014, -32'sd150);
        apb_wr_ok(12'h018, 32'd100);
        apb_wr_ok(12'h000, 32'd1);

        for (n = 0; n < 12; n = n + 1) begin
            m0 = 16'sd50 * n[15:0];
            m1 = -16'sd80 - (n[15:0] * 16'sd20);
            m2 = 16'sd100 - (n[15:0] * 16'sd30);
            push_and_wait(m0, m1, m2, 16'sd0, 16'sd0, 16'sd0, y0, y1, y2);
            ref_step(m0, m1, m2, 16'sd200, -16'sd150, 16'sd100, 1'b0, 1'b0, e0, e1, e2, esat);
            check(y0 === e0 && y1 === e1 && y2 === e2, "SP int bit-accurate match");
            apb_rd_ok(12'h004, rd); check_eq(rd[6:4], esat, "STATUS.SAT flags match");
        end

        // Switch to SP_EXT=1
        apb_wr_ok(12'h000, 32'd3); // EN=1 | SP_EXT=1
        for (n = 0; n < 8; n = n + 1) begin
            s0 = 16'sd600 - n[15:0] * 16'sd40; s1 = -16'sd400; s2 = 16'sd900;
            m0 = -16'sd300; m1 = 16'sd400; m2 = -16'sd100; // drives Axis 2 into saturation (anti-windup!)
            push_and_wait(m0, m1, m2, s0, s1, s2, y0, y1, y2);
            ref_step(m0, m1, m2, s0, s1, s2, 1'b0, 1'b0, e0, e1, e2, esat);
            check(y0 === e0 && y1 === e1 && y2 === e2, "SP_EXT + anti-windup bit-accurate match");
            apb_rd_ok(12'h118, rd); check_eq(rd, ref_integ[2], "INTEG[2] anti-windup frozen matches ref");
        end

        // ------------------------------------------------------------------
        // T4: IHOLD pin & CTRL.ICLR
        // ------------------------------------------------------------------
        $display("T4: IHOLD freeze & CTRL.ICLR clear");
        ihold = 1'b1;
        push_and_wait(16'sd300, 16'sd10, 16'sd10, 16'sd100, 16'sd100, 16'sd100, y0, y1, y2);
        ref_step(16'sd300, 16'sd10, 16'sd10, 16'sd100, 16'sd100, 16'sd100, 1'b1, 1'b0, e0, e1, e2, esat);
        check(y0 === e0 && y1 === e1 && y2 === e2, "IHOLD freezes integrator");
        apb_rd_ok(12'h110, rd); check_eq(rd, ref_integ[0], "INTEG[0] frozen by IHOLD");
        ihold = 1'b0;

        apb_wr_ok(12'h000, 32'h0B); // EN=1 | SP_EXT=1 | ICLR=1
        push_and_wait(16'sd50, -16'sd50, 16'sd20, 16'sd50, -16'sd50, 16'sd20, y0, y1, y2);
        ref_step(16'sd50, -16'sd50, 16'sd20, 16'sd50, -16'sd50, 16'sd20, 1'b0, 1'b1, e0, e1, e2, esat);
        check(y0 == 0 && y1 == 0 && y2 == 0, "ICLR zeroes integ/D/FF cleanly on zero error");

        // ------------------------------------------------------------------
        // T5 & T6: Gains locked while BUSY + Overrun W1C
        // ------------------------------------------------------------------
        $display("T5 & T6: Gain lock while BUSY & Overrun");
        @(posedge clk); #1;
        in_data = 48'd0; sp_ext = 48'd0; in_valid = 1'b1;
        @(posedge clk); #1; in_valid = 1'b0;
        check(busy == 1'b1, "PID busy after in_valid");

        // Attempt to overwrite KP[0] and collide 1 sample while BUSY
        apb_wr_ok(ax_addr(0, 12'h00), 32'h0000_7777);
        @(posedge clk); #1; in_valid = 1'b1; @(posedge clk); #1; in_valid = 1'b0;

        t = 0; while (!out_valid && t < 400) begin @(posedge clk); #1; t = t + 1; end
        check(t < 400, "Busy sample finished");

        apb_rd_ok(ax_addr(0, 12'h00), rd);
        check_eq(rd, 32'h0000_0180, "KP[0] locked while BUSY");
        apb_rd_ok(12'h00C, rd); check_eq(rd, 32'd1, "OVERRUN == 1");
        apb_wr_ok(12'h004, 32'h2);
        apb_rd_ok(12'h004, rd); check(rd[1] == 1'b0, "STATUS.OVR cleared after W1C");

        // ------------------------------------------------------------------
        // T7: Parameterized AXES=5 expanded instance check
        // ------------------------------------------------------------------
        $display("T7: Expanded AXES=5 instance check");
        u5_apb_rd_ok(12'h120, rd);
        check_eq(rd, 32'h0000_0501, "dut5 INFO == {AXES=5, VER=1}");
        // Program axis 4 (index 4) Kp=2.0 (0x0200), SP[4]=100 via extended bank 0x200+4*4 = 0x210
        u5_apb_wr_ok(12'h020 + (4 << 5), 32'h0000_0200);
        u5_apb_wr_ok(12'h200 + (4 * 4),  32'd100);
        u5_apb_wr_ok(12'h000, 32'd1);
        @(posedge clk); #1;
        u5_in_data = {16'sd40, 64'd0}; u5_in_valid = 1'b1;
        @(posedge clk); #1; u5_in_valid = 1'b0;
        t = 0; while (!u5_out_valid && t < 400) begin @(posedge clk); #1; t = t + 1; end
        check(t < 400, "dut5 AXES=5 finished");
        check($signed(u5_out_data[79:64]) == 16'sd120, "dut5 Axis 4 output == (100-40)*2.0 = 120");
        u5_apb_rd_ok(12'h220 + (4 * 4), rd);
        check_eq(rd, 32'd120, "dut5 extended OUT[4] @ 0x230 == 120");

        repeat (10) @(posedge clk);
        if (errors == 0) $display("TB RESULT: PASS");
        else             $display("TB RESULT: FAIL (%0d errors)", errors);
        $finish;
    end

endmodule
