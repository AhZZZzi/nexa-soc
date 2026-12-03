//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_adc.v
//  Module      : tb_nexa_adc
//  Description : Self-checking testbench for nexa_apb_adc. Each DUT is wired to
//                a behavioural analog macro (nexa_adc_macro_model).
//                Prints "TB RESULT: PASS" or "TB RESULT: FAIL".
//  DUTs        : A  4 ch, 12-bit, CMP_SYNC=1, FIFO 8   (main DUT)
//                B  2 ch,  8-bit, CMP_SYNC=0, FIFO 4, model offset +2, RES_PIPE=1
//                C  8 ch, 16-bit, CMP_SYNC=1, FIFO 8, model offset -5, RES_PIPE=1
//                D  1 ch, 10-bit, CMP_SYNC=1, HAS_FIFO=0
//                E  1 ch, 12-bit, 3 trigger inputs, OVS_MAX=3 (oversampling)
//  Tests       : 1  reset state, ID / CAP registers
//                2  single conversion, NEW flag clear-on-read
//                3  code sweep (corner codes) on 12-bit
//                4  multi-channel sweep + result FIFO order
//                5  sample&hold: input held after sampling, tracked during it
//                6  continuous mode, stop by clearing CONT
//                7  disable (EN=0) in the middle of a scan, restart
//                8  FIFO overflow + exact conversion time + saturation (B)
//                9  window watchdog (low / high / in range) + IRQ
//                10 IRQ: end of sweep, FIFO not empty
//                11 external trigger (rising edge only, enable bit)
//                12 PSLVERR (RO, unmapped, channel >= NUM_CH, unaligned)
//                13 byte strobes
//                14 8 channels, 16-bit, negative offset saturation (C)
//                15 start-up delay (READY), trigger queue cleared by EN=0
//                16 DIV changed while running (A)
//                17 build without FIFO (D)
//                18 oversampling: average of 2^n conversions, clamp, BUSY (E)
//                19 trigger matrix: source / edge select (E)
//                20 digital self-test (comparator loopback) (A)
//                21 START with no channel enabled is dropped, BUSY never stuck (A)
//                22 TRIGCFG write while EXT enabled creates no false edge (E)
//                23 DIV < 2 with CMP_SYNC=1 is clamped in hardware (A)
//                (end) simulation-only assertions of every DUT must report 0
//                (stream port of A is checked inside test 4)
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_adc;

    //--------------------------------------------------------------------------
    // Clock / reset
    //--------------------------------------------------------------------------
    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;                     // 100 MHz

    //--------------------------------------------------------------------------
    // APB master
    //--------------------------------------------------------------------------
    reg         psel = 1'b0, penable = 1'b0, pwrite = 1'b0;
    reg  [11:0] paddr  = 12'd0;
    reg  [31:0] pwdata = 32'd0;
    reg  [3:0]  pstrb  = 4'hF;
    reg  [2:0]  tgt    = 3'd0;

    wire psel_a = psel & (tgt == 2'd0);
    wire psel_b = psel & (tgt == 2'd1);
    wire psel_c = psel & (tgt == 2'd2);
    wire psel_d = psel & (tgt == 3'd3);
    wire psel_e = psel & (tgt == 3'd4);

    wire [31:0] prdata_a, prdata_b, prdata_c, prdata_d, prdata_e;
    wire        pready_a, pready_b, pready_c, pready_d, pready_e;
    wire        pslverr_a, pslverr_b, pslverr_c, pslverr_d, pslverr_e;

    wire [31:0] prdata  = (tgt == 0) ? prdata_a  : (tgt == 1) ? prdata_b  :
                          (tgt == 2) ? prdata_c  : (tgt == 3) ? prdata_d : prdata_e;
    wire        pslverr = (tgt == 0) ? pslverr_a : (tgt == 1) ? pslverr_b :
                          (tgt == 2) ? pslverr_c : (tgt == 3) ? pslverr_d : pslverr_e;

    wire irq_a, irq_b, irq_c, irq_d, irq_e;

    //--------------------------------------------------------------------------
    // DUT A + macro model
    //--------------------------------------------------------------------------
    reg  [4*12-1:0] vin_a = {(4*12){1'b0}};
    reg             ext_trig_a = 1'b0;
    wire            pd_a, smp_a, cmp_a;
    wire [2:0]      ch_a;
    wire [11:0]     dac_a;
    wire            strm_vld_a;
    wire [2:0]      strm_ch_a;
    wire [11:0]     strm_dat_a;

    nexa_apb_adc #(.NUM_CH(4), .RES(12), .FIFO_AW(3), .CMP_SYNC(1)) dut_a (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_a), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_a), .pready(pready_a), .pslverr(pslverr_a),
        .adc_pd_o(pd_a), .adc_smp_o(smp_a), .adc_ch_o(ch_a),
        .adc_dac_o(dac_a), .adc_cmp_i(cmp_a),
        .ext_trig_i(ext_trig_a),
        .stream_vld_o(strm_vld_a), .stream_ch_o(strm_ch_a), .stream_data_o(strm_dat_a),
        .irq_o(irq_a)
    );

    nexa_adc_macro_model #(.NUM_CH(4), .RES(12), .OFFSET(0), .CMP_DLY(2)) mdl_a (
        .pd_i(pd_a), .smp_i(smp_a), .ch_i(ch_a), .dac_i(dac_a),
        .cmp_o(cmp_a), .vin_i(vin_a)
    );

    integer    strm_n_a = 0;
    reg [11:0] strm_d_a = 12'd0;
    reg [2:0]  strm_c_a = 3'd0;
    always @(posedge clk) begin
        if (strm_vld_a) begin
            strm_n_a = strm_n_a + 1;
            strm_d_a = strm_dat_a;
            strm_c_a = strm_ch_a;
        end
    end

    //--------------------------------------------------------------------------
    // DUT B + macro model (offset +2)
    //--------------------------------------------------------------------------
    reg  [2*8-1:0]  vin_b = {(2*8){1'b0}};
    wire            pd_b, smp_b, cmp_b;
    wire [2:0]      ch_b;
    wire [7:0]      dac_b;

    nexa_apb_adc #(.NUM_CH(2), .RES(8), .FIFO_AW(2), .CMP_SYNC(0), .RES_PIPE(1)) dut_b (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_b), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_b), .pready(pready_b), .pslverr(pslverr_b),
        .adc_pd_o(pd_b), .adc_smp_o(smp_b), .adc_ch_o(ch_b),
        .adc_dac_o(dac_b), .adc_cmp_i(cmp_b),
        .ext_trig_i(1'b0),
        .stream_vld_o(), .stream_ch_o(), .stream_data_o(),
        .irq_o(irq_b)
    );

    nexa_adc_macro_model #(.NUM_CH(2), .RES(8), .OFFSET(2), .CMP_DLY(2)) mdl_b (
        .pd_i(pd_b), .smp_i(smp_b), .ch_i(ch_b), .dac_i(dac_b),
        .cmp_o(cmp_b), .vin_i(vin_b)
    );

    //--------------------------------------------------------------------------
    // DUT C + macro model (offset -5)
    //--------------------------------------------------------------------------
    reg  [8*16-1:0] vin_c = {(8*16){1'b0}};
    wire            pd_c, smp_c, cmp_c;
    wire [2:0]      ch_c;
    wire [15:0]     dac_c;

    nexa_apb_adc #(.NUM_CH(8), .RES(16), .FIFO_AW(3), .CMP_SYNC(1), .RES_PIPE(1)) dut_c (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_c), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_c), .pready(pready_c), .pslverr(pslverr_c),
        .adc_pd_o(pd_c), .adc_smp_o(smp_c), .adc_ch_o(ch_c),
        .adc_dac_o(dac_c), .adc_cmp_i(cmp_c),
        .ext_trig_i(1'b0),
        .stream_vld_o(), .stream_ch_o(), .stream_data_o(),
        .irq_o(irq_c)
    );

    nexa_adc_macro_model #(.NUM_CH(8), .RES(16), .OFFSET(-5), .CMP_DLY(2)) mdl_c (
        .pd_i(pd_c), .smp_i(smp_c), .ch_i(ch_c), .dac_i(dac_c),
        .cmp_o(cmp_c), .vin_i(vin_c)
    );

    //--------------------------------------------------------------------------
    // DUT D + macro model (no FIFO)
    //--------------------------------------------------------------------------
    reg  [1*10-1:0] vin_d = {(1*10){1'b0}};
    wire            pd_d, smp_d, cmp_d;
    wire [2:0]      ch_d;
    wire [9:0]      dac_d;

    nexa_apb_adc #(.NUM_CH(1), .RES(10), .FIFO_AW(2), .HAS_FIFO(0), .CMP_SYNC(1)) dut_d (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_d), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_d), .pready(pready_d), .pslverr(pslverr_d),
        .adc_pd_o(pd_d), .adc_smp_o(smp_d), .adc_ch_o(ch_d),
        .adc_dac_o(dac_d), .adc_cmp_i(cmp_d),
        .ext_trig_i(1'b0),
        .stream_vld_o(), .stream_ch_o(), .stream_data_o(),
        .irq_o(irq_d)
    );

    nexa_adc_macro_model #(.NUM_CH(1), .RES(10), .OFFSET(0), .CMP_DLY(2)) mdl_d (
        .pd_i(pd_d), .smp_i(smp_d), .ch_i(ch_d), .dac_i(dac_d),
        .cmp_o(cmp_d), .vin_i(vin_d)
    );

    //--------------------------------------------------------------------------
    // DUT E + macro model: 3 trigger inputs, oversampling up to 8x
    //--------------------------------------------------------------------------
    reg  [11:0]     vin_e = 12'd1000;                 // = tbl_e(0)
    reg  [2:0]      trg_e = 3'b000;
    wire            pd_e, smp_e, cmp_e;
    wire [2:0]      ch_e;
    wire [11:0]     dac_e;

    nexa_apb_adc #(.NUM_CH(1), .RES(12), .FIFO_AW(3), .HAS_FIFO(1), .CMP_SYNC(1),
                   .NUM_TRIG(3), .OVS_MAX(3), .HAS_TEST(1)) dut_e (
        .clk(clk), .rst_n(rst_n),
        .psel(psel_e), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata_e), .pready(pready_e), .pslverr(pslverr_e),
        .adc_pd_o(pd_e), .adc_smp_o(smp_e), .adc_ch_o(ch_e),
        .adc_dac_o(dac_e), .adc_cmp_i(cmp_e),
        .ext_trig_i(trg_e),
        .stream_vld_o(), .stream_ch_o(), .stream_data_o(),
        .irq_o(irq_e)
    );

    nexa_adc_macro_model #(.NUM_CH(1), .RES(12), .OFFSET(0), .CMP_DLY(2)) mdl_e (
        .pd_i(pd_e), .smp_i(smp_e), .ch_i(ch_e), .dac_i(dac_e),
        .cmp_o(cmp_e), .vin_i(vin_e)
    );

    // a different analog value for every conversion; raw results are recorded
    // so the testbench can compute the expected average independently
    function [11:0] tbl_e;
        input integer n;
        begin tbl_e = 12'd1000 + ((n * 37) % 101); end
    endfunction

    integer    conv_e = 0;
    reg [11:0] raw_e [0:255];
    always @(posedge dut_e.sar_done) begin
        raw_e[conv_e] = dut_e.sar_data;
        conv_e = conv_e + 1;
        vin_e  = tbl_e(conv_e);                       // next conversion sees this
    end

    //--------------------------------------------------------------------------
    // Conversion time monitor on B (div=0): first smp rise -> sar done
    //--------------------------------------------------------------------------
    time t_smp_b = 0;
    time dt_b    = 0;
    always @(posedge smp_b)          t_smp_b = $time;
    always @(posedge dut_b.sar_done) dt_b    = $time - t_smp_b;

    //--------------------------------------------------------------------------
    // Bookkeeping
    //--------------------------------------------------------------------------
    integer    err_cnt = 0;
    integer    chk_cnt = 0;
    integer    test_id = 0;
    reg [31:0] rd;
    reg        err;

    task check(input [399:0] name, input [31:0] got, input [31:0] exp);
        begin
            chk_cnt = chk_cnt + 1;
            if (got !== exp) begin
                err_cnt = err_cnt + 1;
                $display("[%0t] FAIL (test %0d) %0s : got 0x%08h, expected 0x%08h",
                         $time, test_id, name, got, exp);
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
    localparam [11:0] R_CTRL = 12'h000, R_STATUS = 12'h004, R_IRQEN = 12'h008,
                      R_CLKCFG = 12'h00C, R_CHEN = 12'h010, R_WDCTRL = 12'h014,
                      R_WDLO = 12'h018, R_WDHI = 12'h01C, R_FIFO = 12'h040,
                      R_FSTAT = 12'h044, R_ID = 12'hF00, R_CAP = 12'hF04,
                      R_TRIGCFG = 12'h050, R_OVSCFG = 12'h054,
                      R_TESTCFG = 12'h058, R_TESTCODE = 12'h05C;

    function [11:0] r_data;
        input integer c;
        begin r_data = 12'h020 + (c * 4); end
    endfunction

    localparam [31:0] NEWF = 32'h8000_0000;

    // poll STATUS.EOS (bit 0) on the current target
    task wait_eos;
        integer n;
        begin
            n = 0; rd = 32'd0;
            while (!rd[0] && n < 4000) begin
                apb_read(R_STATUS);
                n = n + 1;
            end
            if (n >= 4000) check("EOS timeout", 1, 0);
        end
    endtask

    // poll STATUS.BUSY (bit 8) until it drops
    task wait_idle;
        integer n;
        begin
            n = 0; rd = 32'h100;
            while (rd[8] && n < 4000) begin
                apb_read(R_STATUS);
                n = n + 1;
            end
            if (n >= 4000) check("IDLE timeout", 1, 0);
        end
    endtask

    // write CTRL, wait for end of sweep, clear EOS
    task sweep(input [31:0] ctrl);
        begin
            apb_write(R_CTRL, ctrl, 4'hF);
            wait_eos;
            apb_write(R_STATUS, 32'h1, 4'hF);
        end
    endtask

    task clr_status;
        begin apb_write(R_STATUS, 32'hF, 4'hF); end
    endtask

    // analog input setters
    task va(input [2:0] c, input [11:0] v); begin vin_a[c*12 +: 12] = v; end endtask
    task vb(input [2:0] c, input [7:0]  v); begin vin_b[c*8  +: 8 ] = v; end endtask
    task vc(input [2:0] c, input [15:0] v); begin vin_c[c*16 +: 16] = v; end endtask
    task vd(input [2:0] c, input [9:0]  v); begin vin_d[c*10 +: 10] = v; end endtask

    // expected results (offset + saturation of the macro models)
    function [31:0] expB;
        input [31:0] v;
        integer t;
        begin
            t = v + 2;
            if (t > 255) t = 255;
            if (t < 0)   t = 0;
            expB = t;
        end
    endfunction

    function [31:0] expC;
        input [31:0] v;
        integer t;
        begin
            t = v - 5;
            if (t > 65535) t = 65535;
            if (t < 0)     t = 0;
            expC = t;
        end
    endfunction

    function [11:0] codeA;
        input integer n;
        begin
            case (n)
                0: codeA = 12'h000;
                1: codeA = 12'h001;
                2: codeA = 12'h7FF;
                3: codeA = 12'h800;
                4: codeA = 12'hFFE;
                5: codeA = 12'hFFF;
                6: codeA = 12'h555;
                default: codeA = 12'hAAA;
            endcase
        end
    endfunction

    function [15:0] codeC;
        input integer n;
        begin
            case (n)
                0: codeC = 16'h0003;
                1: codeC = 16'h1000;
                2: codeC = 16'h2345;
                3: codeC = 16'h7FFF;
                4: codeC = 16'h8000;
                5: codeC = 16'hABCD;
                6: codeC = 16'hFFFE;
                default: codeC = 16'hFFFF;
            endcase
        end
    endfunction

    //--------------------------------------------------------------------------
    // Test sequence
    //--------------------------------------------------------------------------
    integer i, j, q, n0, nn, sh, ovs_w, n_str;
    reg [31:0] sum, expv;

    initial begin
        wait_clk(5);
        #1 rst_n = 1'b1;
        wait_clk(3);

        //======================================================================
        begin_test(1, "reset state, ID / CAP registers");
        tgt = 0;
        rdchk(R_ID,     32'h4144_0C04, "A ID");
        rdchk(R_CAP,    32'h0001_0703, "A CAP");
        rdchk(R_CTRL,   32'h0000_0000, "A CTRL reset");
        rdchk(R_STATUS, 32'h0000_0200, "A STATUS reset (FIFO empty)");
        rdchk(R_IRQEN,  32'h0000_0000, "A IRQEN reset");
        rdchk(R_CLKCFG, 32'h0004_0203, "A CLKCFG reset");
        rdchk(R_CHEN,   32'h0000_0000, "A CHEN reset");
        rdchk(R_WDCTRL, 32'h0000_0000, "A WDCTRL reset");
        rdchk(R_WDLO,   32'h0000_0000, "A WDLO reset");
        rdchk(R_WDHI,   32'h0000_0FFF, "A WDHI reset");
        rdchk(R_FSTAT,  32'h0000_0000, "A FSTAT reset");
        rdchk(R_TRIGCFG,  32'h0000_0010, "A TRIGCFG reset (src 0, rising)");
        rdchk(R_OVSCFG,   32'h0000_0000, "A OVSCFG reset");
        rdchk(R_TESTCFG,  32'h0000_0000, "A TESTCFG reset");
        rdchk(R_TESTCODE, 32'h0000_0000, "A TESTCODE reset");
        rdchk(R_FIFO,   32'h8000_0000, "A FIFO empty");
        rdchk(r_data(0), 32'h0000_0000, "A DATA0 reset");
        check("A IRQ off", irq_a, 0);
        check("A macro powered down", pd_a, 1);
        tgt = 1;
        rdchk(R_ID,     32'h4144_0802, "B ID");
        rdchk(R_CAP,    32'h0001_0E02, "B CAP");
        rdchk(R_WDHI,   32'h0000_00FF, "B WDHI reset");
        tgt = 2;
        rdchk(R_ID,     32'h4144_1008, "C ID");
        rdchk(R_CAP,    32'h0001_0F03, "C CAP");
        rdchk(R_WDHI,   32'h0000_FFFF, "C WDHI reset");

        //======================================================================
        begin_test(2, "single conversion, NEW flag clear-on-read");
        tgt = 0;
        apb_write(R_CLKCFG, 32'h0000_0203, 4'hF);    // div 3, smp 2, startup 0
        apb_write(R_CHEN,   32'h1, 4'hF);
        va(0, 12'h5A3);
        apb_write(R_CTRL, 32'h9, 4'hF);              // EN + START
        check("A pd low while EN", pd_a, 0);
        wait_eos;
        rdchk(r_data(0), NEWF | 32'h5A3, "A DATA0 + NEW");
        rdchk(r_data(0), 32'h5A3,        "A DATA0 NEW cleared");
        rdchk(R_CTRL, 32'h1, "A CTRL (START reads 0)");
        apb_write(R_STATUS, 32'h1, 4'hF);
        apb_read(R_STATUS);
        check("A EOS cleared", rd[0], 0);
        check("A idle", rd[8], 0);

        //======================================================================
        begin_test(3, "code sweep, corner codes (12-bit)");
        for (i = 0; i < 8; i = i + 1) begin
            va(0, codeA(i));
            sweep(32'h9);
            rdchk(r_data(0), NEWF | codeA(i), "A code");
        end

        //======================================================================
        begin_test(4, "multi-channel sweep + FIFO order");
        apb_write(R_CHEN, 32'hB, 4'hF);              // ch 0,1,3
        va(0, 12'h111); va(1, 12'h222); va(2, 12'h333); va(3, 12'h444);
        n_str = strm_n_a;
        sweep(32'h19);                               // EN + START + FIFO_EN
        check("A stream: 3 results", strm_n_a - n_str, 3);
        check("A stream: last ch",   strm_c_a, 3);
        check("A stream: last data", strm_d_a, 12'h444);
        rdchk(r_data(0), NEWF | 32'h111, "A DATA0");
        rdchk(r_data(1), NEWF | 32'h222, "A DATA1");
        rdchk(r_data(2), 32'h0000_0000,  "A DATA2 (disabled)");
        rdchk(r_data(3), NEWF | 32'h444, "A DATA3");
        rdchk(R_FSTAT, 3, "A FIFO count");
        rdchk(R_FIFO, 32'h0000_0111, "A FIFO pop ch0");
        rdchk(R_FIFO, 32'h0001_0222, "A FIFO pop ch1");
        rdchk(R_FIFO, 32'h0003_0444, "A FIFO pop ch3");
        rdchk(R_FIFO, 32'h8000_0000, "A FIFO empty");
        rdchk(R_FSTAT, 0, "A FIFO count 0");

        //======================================================================
        begin_test(5, "sample&hold: hold after sampling, track during it");
        apb_write(R_CLKCFG, 32'h0000_0803, 4'hF);    // div 3, smp 8
        apb_write(R_CHEN, 32'h1, 4'hF);
        va(0, 12'h111);
        apb_write(R_CTRL, 32'h9, 4'hF);
        @(negedge smp_a);                            // sampling is over
        va(0, 12'h999);                              // must NOT be converted
        wait_eos;
        apb_write(R_STATUS, 32'h1, 4'hF);
        rdchk(r_data(0), NEWF | 32'h111, "A held value");
        va(0, 12'h111);
        apb_write(R_CTRL, 32'h9, 4'hF);
        @(posedge smp_a);                            // sampling started
        #1 va(0, 12'h222);                           // inside the window
        wait_eos;
        apb_write(R_STATUS, 32'h1, 4'hF);
        rdchk(r_data(0), NEWF | 32'h222, "A tracked value");

        //======================================================================
        begin_test(6, "continuous mode, stop by clearing CONT");
        apb_write(R_CLKCFG, 32'h0000_0203, 4'hF);
        apb_write(R_CHEN, 32'h3, 4'hF);
        va(0, 12'h100); va(1, 12'h200);
        apb_write(R_CTRL, 32'hB, 4'hF);              // EN + CONT + START
        wait_eos;
        va(0, 12'h300);
        wait_clk(1000);                              // several sweeps
        clr_status;
        wait_eos;                                    // a NEW sweep completed
        rdchk(r_data(0), NEWF | 32'h300, "A DATA0 follows input");
        rdchk(r_data(1), NEWF | 32'h200, "A DATA1");
        apb_write(R_CTRL, 32'h1, 4'hF);              // CONT off
        wait_idle;
        clr_status;
        wait_clk(800);
        apb_read(R_STATUS);
        check("A no more sweeps", rd[0], 0);
        check("A idle", rd[8], 0);

        //======================================================================
        begin_test(7, "disable in the middle of a scan, restart");
        apb_write(R_CHEN, 32'h3, 4'hF);
        apb_write(R_CTRL, 32'hB, 4'hF);
        wait_clk(60);
        apb_write(R_CTRL, 32'h0, 4'hF);              // EN = 0
        wait_clk(10);
        apb_read(R_STATUS);
        check("A busy/ready/empty after abort", rd[10:8], 3'b010);
        check("A pd high", pd_a, 1);
        check("A smp low", smp_a, 0);
        clr_status;
        apb_write(R_CHEN, 32'h1, 4'hF);
        va(0, 12'h321);
        sweep(32'h9);
        rdchk(r_data(0), NEWF | 32'h321, "A after restart");

        //======================================================================
        begin_test(8, "B: FIFO overflow, conversion time, saturation");
        tgt = 1;
        apb_write(R_CLKCFG, 32'h0, 4'hF);            // div 0, smp 0, startup 0
        apb_write(R_CHEN, 32'h3, 4'hF);
        vb(0, 8'd10);  vb(1, 8'd250);
        sweep(32'h19);                               // sweep 1 -> 2 entries
        check("B conversion = 9 clk", dt_b / 10, 9);
        vb(0, 8'd20);  vb(1, 8'd254);
        sweep(32'h19);                               // sweep 2 -> 4 entries
        rdchk(R_FSTAT, 4, "B FIFO full");
        apb_read(R_STATUS);
        check("B no overflow yet", rd[1], 0);
        vb(0, 8'd30);  vb(1, 8'd100);
        sweep(32'h19);                               // sweep 3 -> dropped
        apb_read(R_STATUS);
        check("B OVR set", rd[1], 1);
        rdchk(R_FSTAT, 4, "B FIFO still 4");
        rdchk(r_data(0), NEWF | expB(30),  "B DATA0 keeps updating");
        rdchk(r_data(1), NEWF | expB(100), "B DATA1 keeps updating");
        rdchk(R_FIFO, expB(10),         "B pop 1 (oldest)");
        rdchk(R_FIFO, (32'h0001_0000 | expB(250)),  "B pop 2");
        rdchk(R_FIFO, expB(20),         "B pop 3");
        rdchk(R_FIFO, (32'h0001_0000 | expB(254)),  "B pop 4 (saturated)");
        rdchk(R_FIFO, 32'h8000_0000, "B FIFO empty");
        apb_write(R_STATUS, 32'h2, 4'hF);
        apb_read(R_STATUS);
        check("B OVR cleared (W1C)", rd[1], 0);
        apb_write(R_CTRL, 32'h0, 4'hF);

        //======================================================================
        begin_test(9, "A: window watchdog + IRQ");
        tgt = 0;
        apb_write(R_CLKCFG, 32'h0000_0203, 4'hF);
        apb_write(R_CHEN, 32'h2, 4'hF);              // ch 1 only
        apb_write(R_WDLO, 32'h100, 4'hF);
        apb_write(R_WDHI, 32'hE00, 4'hF);
        apb_write(R_WDCTRL, 32'h0000_0101, 4'hF);    // EN, watch ch 1
        apb_write(R_IRQEN, 32'hC, 4'hF);             // WD_LO | WD_HI
        clr_status;
        va(1, 12'h080);
        sweep(32'h9);
        wait_clk(3);
        apb_read(R_STATUS);
        check("A WD_LO only", rd[3:0], 4'b0100);
        check("A IRQ (wd lo)", irq_a, 1);
        clr_status;
        wait_clk(3);
        check("A IRQ cleared", irq_a, 0);
        va(1, 12'hF00);
        sweep(32'h9);
        wait_clk(3);
        apb_read(R_STATUS);
        check("A WD_HI only", rd[3:0], 4'b1000);
        clr_status;
        va(1, 12'h800);
        sweep(32'h9);
        wait_clk(3);
        apb_read(R_STATUS);
        check("A in range: no flag", rd[3:0], 4'b0000);
        apb_write(R_WDCTRL, 32'h0, 4'hF);            // watchdog off
        va(1, 12'h080);
        sweep(32'h9);
        wait_clk(3);
        apb_read(R_STATUS);
        check("A WD disabled: no flag", rd[3:0], 4'b0000);
        apb_write(R_IRQEN, 32'h0, 4'hF);

        //======================================================================
        begin_test(10, "A: IRQ end of sweep / FIFO not empty");
        apb_write(R_CHEN, 32'h1, 4'hF);
        va(0, 12'h0A5);
        apb_write(R_IRQEN, 32'h1, 4'hF);             // EOS
        apb_write(R_CTRL, 32'h9, 4'hF);
        wait_eos;
        wait_clk(3);
        check("A IRQ eos", irq_a, 1);
        apb_write(R_STATUS, 32'h1, 4'hF);
        wait_clk(3);
        check("A IRQ eos cleared", irq_a, 0);
        apb_write(R_IRQEN, 32'h10, 4'hF);            // FIFO_NE
        sweep(32'h19);
        wait_clk(3);
        check("A IRQ fifo ne", irq_a, 1);
        rdchk(R_FIFO, 32'h0000_00A5, "A FIFO word");
        wait_clk(3);
        check("A IRQ fifo ne cleared", irq_a, 0);
        apb_write(R_IRQEN, 32'h0, 4'hF);
        apb_write(R_CTRL, 32'h0, 4'hF);

        //======================================================================
        begin_test(11, "A: external trigger");
        va(0, 12'h4AB);
        apb_write(R_CTRL, 32'h5, 4'hF);              // EN + EXT_TRIG_EN
        wait_clk(20);
        apb_read(R_STATUS);
        check("A idle without trigger", rd[8], 0);
        ext_trig_a = 1'b1; wait_clk(6); ext_trig_a = 1'b0;
        wait_clk(800);
        apb_read(R_STATUS);
        check("A EOS after ext trigger", rd[0], 1);
        rdchk(r_data(0), NEWF | 32'h4AB, "A DATA0 ext trigger");
        clr_status;
        wait_clk(800);
        apb_read(R_STATUS);
        check("A edge only: one sweep", rd[0], 0);
        apb_write(R_CTRL, 32'h1, 4'hF);              // EXT_TRIG_EN off
        ext_trig_a = 1'b1; wait_clk(6); ext_trig_a = 1'b0;
        wait_clk(800);
        apb_read(R_STATUS);
        check("A ext trigger disabled", rd[0], 0);
        apb_write(R_CTRL, 32'h0, 4'hF);

        //======================================================================
        begin_test(12, "A: PSLVERR");
        apb_write(r_data(0), 32'h1, 4'hF);  check("A write DATA0",      err, 1);
        apb_read(r_data(1));                check("A read DATA1 ok",    err, 0);
        apb_read(r_data(5));                check("A DATA5 >= NUM_CH",  err, 1);
        apb_read(12'h080);                  check("A unmapped 0x080",   err, 1);
        apb_read(12'h400);                  check("A unmapped 0x400",   err, 1);
        apb_read(12'h001);                  check("A unaligned",        err, 1);
        apb_read(12'hF08);                  check("A unmapped 0xF08",   err, 1);
        apb_write(R_ID, 32'h0, 4'hF);       check("A write ID",         err, 1);
        apb_write(R_FIFO, 32'h0, 4'hF);     check("A write FIFO",       err, 1);
        apb_read(R_FIFO);                   check("A read FIFO ok",     err, 0);
        apb_write(R_FSTAT, 32'h0, 4'hF);    check("A write FSTAT",      err, 1);
        apb_write(R_STATUS, 32'h0, 4'hF);   check("A write STATUS ok",  err, 0);
        apb_write(R_CTRL, 32'h0, 4'hF);     check("A write CTRL ok",    err, 0);

        //======================================================================
        begin_test(13, "A: byte strobes");
        apb_write(R_CLKCFG, 32'h0004_0A07, 4'hF);
        rdchk(R_CLKCFG, 32'h0004_0A07, "A CLKCFG full write");
        apb_write(R_CLKCFG, 32'hFFFF_FF05, 4'b0001);
        rdchk(R_CLKCFG, 32'h0004_0A05, "A CLKCFG byte 0 only");
        apb_write(R_CLKCFG, 32'h0000_0000, 4'b0100);
        rdchk(R_CLKCFG, 32'h0000_0A05, "A CLKCFG byte 2 only");
        apb_write(R_CLKCFG, 32'h0000_0203, 4'hF);

        //======================================================================
        begin_test(14, "C: 8 channels, 16-bit, offset -5 with saturation");
        tgt = 2;
        apb_write(R_CLKCFG, 32'h0000_0102, 4'hF);    // div 2 (min with CMP_SYNC)
        apb_write(R_CHEN, 32'hFF, 4'hF);
        for (i = 0; i < 8; i = i + 1) vc(i, codeC(i));
        sweep(32'h9);
        for (i = 0; i < 8; i = i + 1)
            rdchk(r_data(i), NEWF | expC(codeC(i)), "C DATAn");
        apb_read(r_data(7));
        check("C DATA7 ok", err, 0);
        apb_write(R_CTRL, 32'h0, 4'hF);

        //======================================================================
        begin_test(15, "A: start-up delay, trigger queue cleared by EN=0");
        tgt = 0;
        apb_write(R_CLKCFG, 32'h0014_0203, 4'hF);    // startup 20 ticks
        apb_write(R_CHEN, 32'h1, 4'hF);
        va(0, 12'h0F0);
        apb_write(R_CTRL, 32'h9, 4'hF);
        apb_read(R_STATUS);
        check("A not ready yet", rd[10], 0);
        check("A busy (trigger pending)", rd[8], 1);
        wait_eos;
        apb_write(R_STATUS, 32'h1, 4'hF);
        rdchk(r_data(0), NEWF | 32'h0F0, "A result after startup");
        apb_read(R_STATUS);
        check("A ready", rd[10], 1);
        apb_write(R_CTRL, 32'h0, 4'hF);
        wait_clk(3);
        apb_write(R_CTRL, 32'h8, 4'hF);              // START while disabled
        wait_clk(5);
        apb_write(R_CTRL, 32'h1, 4'hF);              // enable: no stale start
        wait_clk(1500);
        apb_read(R_STATUS);
        check("A stale trigger dropped (EOS)", rd[0], 0);
        check("A stale trigger dropped (busy)", rd[8], 0);
        apb_write(R_CTRL, 32'h0, 4'hF);

        //======================================================================
        begin_test(16, "A: DIV changed while running");
        tgt = 0;
        apb_write(R_CLKCFG, 32'h0000_0207, 4'hF);    // div 7
        apb_write(R_CHEN, 32'h3, 4'hF);
        va(0, 12'h0C3); va(1, 12'h3C0);
        apb_write(R_CTRL, 32'hB, 4'hF);              // EN + CONT + START
        wait_clk(300);
        apb_write(R_CLKCFG, 32'h0000_0202, 4'hF);    // div 2, still running
        va(0, 12'h1D5);
        wait_clk(1200);
        clr_status;
        wait_eos;                                    // sweep finished at new speed
        rdchk(r_data(0), NEWF | 32'h1D5, "A DATA0 after DIV change");
        rdchk(r_data(1), NEWF | 32'h3C0, "A DATA1 after DIV change");
        apb_write(R_CTRL, 32'h1, 4'hF);              // CONT off
        wait_idle;
        clr_status;                                  // last sweep left EOS set
        apb_write(R_CTRL, 32'h0, 4'hF);

        //======================================================================
        begin_test(17, "D: HAS_FIFO = 0, 10-bit, 1 channel");
        tgt = 3;
        rdchk(R_ID,  32'h4144_0A01, "D ID");
        rdchk(R_CAP, 32'h0001_0502, "D CAP (no FIFO)");
        apb_write(R_CLKCFG, 32'h0000_0102, 4'hF);
        apb_write(R_CHEN, 32'h1, 4'hF);
        vd(0, 10'h2A5);
        sweep(32'h19);                               // FIFO_EN set, but no FIFO
        rdchk(r_data(0), NEWF | 32'h2A5, "D DATA0");
        rdchk(R_FSTAT, 0, "D FSTAT");
        rdchk(R_FIFO, 32'h8000_0000, "D FIFO always empty");
        apb_read(R_STATUS);
        check("D OVR never set", rd[1], 0);
        check("D FIFO_EMPTY", rd[9], 1);
        apb_write(R_CTRL, 32'h0, 4'hF);

        //======================================================================
        begin_test(18, "E: oversampling, average of 2^n conversions");
        tgt = 4;
        rdchk(R_ID,  32'h4144_0C01, "E ID");
        rdchk(R_CAP, 32'h0003_3703, "E CAP");
        apb_write(R_CLKCFG, 32'h0000_0102, 4'hF);
        apb_write(R_CHEN, 32'h1, 4'hF);
        for (j = 0; j < 4; j = j + 1) begin
            case (j)
                0: begin ovs_w = 0; nn = 1; sh = 0; end
                1: begin ovs_w = 2; nn = 4; sh = 2; end
                2: begin ovs_w = 3; nn = 8; sh = 3; end
                default: begin ovs_w = 5; nn = 8; sh = 3; end   // clamped to OVS_MAX
            endcase
            apb_write(R_OVSCFG, ovs_w, 4'hF);
            rdchk(R_OVSCFG, ovs_w, "E OVSCFG readback");
            n0 = conv_e;
            sweep(32'h19);
            check("E conversions per sweep", conv_e - n0, nn);
            check("E raw = analog input",    raw_e[n0], tbl_e(n0));
            sum = 0;
            for (q = 0; q < nn; q = q + 1) sum = sum + raw_e[n0 + q];
            expv = sum >> sh;
            rdchk(r_data(0), NEWF | expv, "E averaged DATA0");
            rdchk(R_FSTAT, 1, "E one FIFO entry per sweep");
            rdchk(R_FIFO, expv, "E FIFO word");
        end
        // BUSY must cover the averaging pipeline: DATA is valid when BUSY drops
        apb_write(R_OVSCFG, 3, 4'hF);
        n0 = conv_e;
        apb_write(R_CTRL, 32'h19, 4'hF);
        wait_idle;
        sum = 0;
        for (q = 0; q < 8; q = q + 1) sum = sum + raw_e[n0 + q];
        expv = sum >> 3;
        rdchk(r_data(0), NEWF | expv, "E DATA0 valid when BUSY drops");
        rdchk(R_FIFO, expv, "E FIFO word (busy test)");
        wait_clk(10);
        clr_status;
        apb_write(R_OVSCFG, 0, 4'hF);
        apb_write(R_CTRL, 32'h0, 4'hF);

        //======================================================================
        begin_test(19, "E: trigger matrix (source / edge select)");
        tgt = 4;
        trg_e = 3'b000;
        apb_write(R_CLKCFG, 32'h0000_0102, 4'hF);
        apb_write(R_CHEN, 32'h1, 4'hF);
        apb_write(R_TRIGCFG, 32'h0000_0021, 4'hF);   // src 1, falling edge
        rdchk(R_TRIGCFG, 32'h0000_0021, "E TRIGCFG readback");
        apb_write(R_CTRL, 32'h5, 4'hF);              // EN + EXT_TRIG_EN
        clr_status;
        trg_e[1] = 1'b1;  wait_clk(400);             // rising edge: ignored
        apb_read(R_STATUS);  check("E src1 rising ignored", rd[0], 0);
        trg_e[1] = 1'b0;  wait_clk(400);             // falling edge: triggers
        apb_read(R_STATUS);  check("E src1 falling triggers", rd[0], 1);
        clr_status;
        trg_e[0] = 1'b1;  wait_clk(10);  trg_e[0] = 1'b0;   // other sources
        trg_e[2] = 1'b1;  wait_clk(10);  trg_e[2] = 1'b0;
        wait_clk(400);
        apb_read(R_STATUS);  check("E other sources ignored", rd[0], 0);
        apb_write(R_CTRL, 32'h1, 4'hF);              // EXT off while changing
        apb_write(R_TRIGCFG, 32'h0000_0032, 4'hF);   // src 2, both edges
        apb_write(R_CTRL, 32'h5, 4'hF);
        trg_e[2] = 1'b1;  wait_clk(400);
        apb_read(R_STATUS);  check("E src2 both: rising", rd[0], 1);
        clr_status;
        trg_e[2] = 1'b0;  wait_clk(400);
        apb_read(R_STATUS);  check("E src2 both: falling", rd[0], 1);
        clr_status;
        apb_write(R_CTRL, 32'h1, 4'hF);
        apb_write(R_TRIGCFG, 32'h0000_0015, 4'hF);   // src 5 >= NUM_TRIG
        apb_write(R_CTRL, 32'h5, 4'hF);
        trg_e = 3'b111;  wait_clk(10);  trg_e = 3'b000;
        wait_clk(400);
        apb_read(R_STATUS);  check("E SRC out of range", rd[0], 0);
        apb_write(R_CTRL, 32'h1, 4'hF);
        apb_write(R_TRIGCFG, 32'h0000_0000, 4'hF);   // no edge selected
        apb_write(R_CTRL, 32'h5, 4'hF);
        trg_e[0] = 1'b1;  wait_clk(10);  trg_e[0] = 1'b0;
        wait_clk(400);
        apb_read(R_STATUS);  check("E EDGE = none", rd[0], 0);
        apb_write(R_TRIGCFG, 32'h0000_0010, 4'hF);   // back to reset value
        apb_write(R_CTRL, 32'h0, 4'hF);

        //======================================================================
        begin_test(20, "A: digital self-test, comparator loopback");
        tgt = 0;
        clr_status;                                  // no stale EOS from earlier tests
        apb_write(R_CLKCFG, 32'h0000_0203, 4'hF);
        apb_write(R_CHEN, 32'h1, 4'hF);
        va(0, 12'hFFF);                              // analog input deliberately different
        apb_write(R_TESTCODE, 32'h5A5, 4'hF);
        rdchk(R_TESTCODE, 32'h5A5, "A TESTCODE readback");
        apb_write(R_TESTCFG, 32'h1, 4'hF);
        rdchk(R_TESTCFG, 32'h1, "A TESTCFG readback");
        sweep(32'h9);
        rdchk(r_data(0), NEWF | 32'h5A5, "A loopback 0x5A5");
        for (i = 0; i < 8; i = i + 1) begin
            apb_write(R_TESTCODE, codeA(i), 4'hF);
            sweep(32'h9);
            rdchk(r_data(0), NEWF | codeA(i), "A loopback code");
        end
        apb_write(R_TESTCFG, 32'h0, 4'hF);           // analog path again
        va(0, 12'h123);
        sweep(32'h9);
        rdchk(r_data(0), NEWF | 32'h123, "A analog path after test mode");
        apb_write(R_CTRL, 32'h0, 4'hF);

        //======================================================================
        begin_test(21, "A: START with no channel enabled is dropped");
        tgt = 0;
        apb_write(R_CLKCFG, 32'h0000_0203, 4'hF);
        apb_write(R_CHEN, 32'h0, 4'hF);
        clr_status;
        apb_write(R_CTRL, 32'h9, 4'hF);              // EN + START, CHEN = 0
        wait_clk(50);
        apb_read(R_STATUS);
        check("A BUSY not stuck", rd[8], 0);
        check("A no sweep",       rd[0], 0);
        apb_write(R_CHEN, 32'h1, 4'hF);              // channel enabled afterwards
        wait_clk(600);
        apb_read(R_STATUS);
        check("A dropped START not replayed", rd[0], 0);
        check("A still idle",                 rd[8], 0);
        va(0, 12'h2C4);
        sweep(32'h9);                                // a real START works
        rdchk(r_data(0), NEWF | 32'h2C4, "A DATA0 after real START");
        apb_write(R_CTRL, 32'h0, 4'hF);

        //======================================================================
        begin_test(22, "E: TRIGCFG write while EXT enabled, no false edge");
        tgt = 4;
        trg_e = 3'b000;
        apb_write(R_CLKCFG, 32'h0000_0102, 4'hF);
        apb_write(R_CHEN, 32'h1, 4'hF);
        apb_write(R_CTRL, 32'h1, 4'hF);
        apb_write(R_TRIGCFG, 32'h0000_0012, 4'hF);   // src 2, rising
        trg_e = 3'b001;                              // input 0 is high
        wait_clk(20);
        clr_status;
        apb_write(R_CTRL, 32'h5, 4'hF);              // EXT enabled
        wait_clk(10);
        apb_write(R_TRIGCFG, 32'h0000_0010, 4'hF);   // switch to src 0 (high), rising
        wait_clk(400);
        apb_read(R_STATUS);
        check("E no false edge on SRC change", rd[0], 0);
        trg_e[0] = 1'b0;  wait_clk(20);              // falling: ignored (rising only)
        trg_e[0] = 1'b1;  wait_clk(400);             // real rising edge
        apb_read(R_STATUS);
        check("E real edge still triggers", rd[0], 1);
        clr_status;
        trg_e = 3'b000;
        apb_write(R_CTRL, 32'h0, 4'hF);

        //======================================================================
        begin_test(23, "A: DIV < 2 with CMP_SYNC = 1 is clamped in hardware");
        tgt = 0;
        apb_write(R_CHEN, 32'h1, 4'hF);
        apb_write(R_CLKCFG, 32'h0000_0200, 4'hF);    // DIV 0 (would break the 2-FF sync)
        rdchk(R_CLKCFG, 32'h0000_0200, "A CLKCFG reads back what was written");
        va(0, 12'h6D2);
        sweep(32'h9);
        rdchk(r_data(0), NEWF | 32'h6D2, "A DIV=0 result still correct");
        apb_write(R_CLKCFG, 32'h0000_0201, 4'hF);    // DIV 1
        va(0, 12'hA39);
        sweep(32'h9);
        rdchk(r_data(0), NEWF | 32'hA39, "A DIV=1 result still correct");
        apb_write(R_CTRL, 32'h0, 4'hF);

        //======================================================================
        // Final result
        //======================================================================
        wait_clk(5);
        check("A assertions", dut_a.chk_err + dut_a.u_sar.chk_err + dut_a.u_seq.chk_err, 0);
        check("B assertions", dut_b.chk_err + dut_b.u_sar.chk_err + dut_b.u_seq.chk_err, 0);
        check("C assertions", dut_c.chk_err + dut_c.u_sar.chk_err + dut_c.u_seq.chk_err, 0);
        check("D assertions", dut_d.chk_err + dut_d.u_sar.chk_err + dut_d.u_seq.chk_err, 0);
        check("E assertions", dut_e.chk_err + dut_e.u_sar.chk_err + dut_e.u_seq.chk_err, 0);
        $display("");
        $display("======================================");
        if (err_cnt == 0)
            $display("  TB RESULT: PASS (%0d checks)", chk_cnt);
        else
            $display("  TB RESULT: FAIL (%0d errors / %0d checks)", err_cnt, chk_cnt);
        $display("======================================");
        $finish;
    end

    // global timeout
    initial begin
        #50_000_000;
        $display("TB RESULT: FAIL (global timeout)");
        $finish;
    end

endmodule
