//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_adc_soc.v
//  Module      : tb_nexa_adc_soc
//  Description : Integration check WITHOUT touching any original file: the ADC
//                slot wrapper is placed behind the real nexa_apb_mux (SLOT_EN
//                overridden by a parameter here), next to a dummy peripheral on
//                slot 4, driven with the same one-hot PSEL / PADDR[16:12] slot
//                decode the SoC bus uses.
//                Prints "TB RESULT: PASS" or "TB RESULT: FAIL".
//  Tests       : 1  ID through the mux (slot 22), PREADY=1, no PSLVERR
//                2  another slot still answers with its own data (OR-combine)
//                3  full conversion through the mux
//                4  access to another slot never reaches the ADC registers
//                5  PSLVERR path through the mux, PREADY on a pruned slot
//                6  IRQ line
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_adc_soc;

    localparam NUM_SLOTS = 32;
    localparam S_ADC     = 22;
    localparam S_DUMMY   = 4;

    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    //--------------------------------------------------------------------------
    // APB master -> one-hot PSEL decode (as the SoC does with PADDR[16:12])
    //--------------------------------------------------------------------------
    reg         m_psel = 1'b0, m_penable = 1'b0, m_pwrite = 1'b0;
    reg  [16:0] m_paddr  = 17'd0;
    reg  [31:0] m_pwdata = 32'd0;
    reg  [3:0]  m_pstrb  = 4'hF;

    wire [NUM_SLOTS-1:0] psel_vec = m_psel ? (32'd1 << m_paddr[16:12]) : 32'd0;

    //--------------------------------------------------------------------------
    // ADC behind the slot wrapper + analog model
    //--------------------------------------------------------------------------
    wire [NUM_SLOTS-1:0]    adc_pready, adc_pslverr;
    wire [NUM_SLOTS*32-1:0] adc_prdata;
    wire                    pd, smp, cmp, irq;
    wire [2:0]              chsel;
    wire [11:0]             dac;
    reg  [4*12-1:0]         vin = {(4*12){1'b0}};

    nexa_adc_slot #(.NUM_SLOTS(NUM_SLOTS), .SLOT(S_ADC),
                    .NUM_CH(4), .RES(12), .FIFO_AW(3), .CMP_SYNC(1)) dut (
        .clk(clk), .rst_n(rst_n),
        .apb_psel_i(psel_vec), .apb_penable_i(m_penable), .apb_pwrite_i(m_pwrite),
        .apb_paddr_i(m_paddr[11:0]), .apb_pwdata_i(m_pwdata), .apb_pstrb_i(m_pstrb),
        .apb_pready_o(adc_pready), .apb_pslverr_o(adc_pslverr), .apb_prdata_o(adc_prdata),
        .adc_pd_o(pd), .adc_smp_o(smp), .adc_ch_o(chsel), .adc_dac_o(dac),
        .adc_cmp_i(cmp), .ext_trig_i(1'b0),
        .stream_vld_o(), .stream_ch_o(), .stream_data_o(), .irq_o(irq)
    );

    nexa_adc_macro_model #(.NUM_CH(4), .RES(12), .OFFSET(0), .CMP_DLY(2)) mdl (
        .pd_i(pd), .smp_i(smp), .ch_i(chsel), .dac_i(dac), .cmp_o(cmp), .vin_i(vin)
    );

    //--------------------------------------------------------------------------
    // Dummy peripheral on slot 4 (constant answer) - same vector style
    //--------------------------------------------------------------------------
    wire [NUM_SLOTS-1:0]    dmy_pready  = 32'd1 << S_DUMMY;
    wire [NUM_SLOTS-1:0]    dmy_pslverr = 32'd0;
    wire [NUM_SLOTS*32-1:0] dmy_prdata  =
         {{(NUM_SLOTS*32-32){1'b0}}, 32'hDEAD_BEEF} << (S_DUMMY*32);

    //--------------------------------------------------------------------------
    // The real APB mux, slots 4 and 22 enabled through its parameter
    //--------------------------------------------------------------------------
    wire        mux_pready, mux_pslverr;
    wire [31:0] mux_prdata;

    nexa_apb_mux #(.SLOT_EN((32'd1 << S_ADC) | (32'd1 << S_DUMMY))) u_mux (
        .psel     (psel_vec),
        .pready_i (adc_pready  | dmy_pready),
        .pslverr_i(adc_pslverr | dmy_pslverr),
        .prdata_i (adc_prdata  | dmy_prdata),
        .pready_o (mux_pready), .pslverr_o(mux_pslverr), .prdata_o(mux_prdata)
    );

    //--------------------------------------------------------------------------
    // Bookkeeping + APB tasks (response taken from the mux outputs)
    //--------------------------------------------------------------------------
    integer    err_cnt = 0, chk_cnt = 0, test_id = 0;
    reg [31:0] rd;
    reg        err, rdy;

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
        begin test_id = id; $display("[TEST %0d] %0s", id, name); end
    endtask

    task apb_write(input [4:0] slot, input [11:0] off, input [31:0] d);
        begin
            @(posedge clk); #1;
            m_psel = 1'b1; m_penable = 1'b0; m_pwrite = 1'b1;
            m_paddr = {slot, off}; m_pwdata = d; m_pstrb = 4'hF;
            @(posedge clk); #1;
            m_penable = 1'b1;
            @(negedge clk);
            err = mux_pslverr; rdy = mux_pready;
            @(posedge clk); #1;
            m_psel = 1'b0; m_penable = 1'b0; m_pwrite = 1'b0;
        end
    endtask

    task apb_read(input [4:0] slot, input [11:0] off);
        begin
            @(posedge clk); #1;
            m_psel = 1'b1; m_penable = 1'b0; m_pwrite = 1'b0;
            m_paddr = {slot, off}; m_pstrb = 4'hF;
            @(posedge clk); #1;
            m_penable = 1'b1;
            @(negedge clk);
            rd = mux_prdata; err = mux_pslverr; rdy = mux_pready;
            @(posedge clk); #1;
            m_psel = 1'b0; m_penable = 1'b0;
        end
    endtask

    task wait_clk(input integer n);
        begin repeat (n) @(posedge clk); end
    endtask

    task wait_eos;
        integer n;
        begin
            n = 0; rd = 32'd0;
            while (!rd[0] && n < 4000) begin
                apb_read(S_ADC, 12'h004);
                n = n + 1;
            end
            if (n >= 4000) check("EOS timeout", 1, 0);
        end
    endtask

    //--------------------------------------------------------------------------
    initial begin
        wait_clk(5);
        #1 rst_n = 1'b1;
        wait_clk(3);

        //======================================================================
        begin_test(1, "ID through the real APB mux");
        apb_read(S_ADC, 12'hF00);
        check("ID",       rd,  32'h4144_0C04);
        check("PREADY",   rdy, 1);
        check("no error", err, 0);

        //======================================================================
        begin_test(2, "OR-combine with another slot");
        apb_read(S_DUMMY, 12'h000);
        check("dummy data", rd,  32'hDEAD_BEEF);
        check("dummy err",  err, 0);
        apb_read(S_ADC, 12'h00C);
        check("ADC CLKCFG (no dummy bits)", rd, 32'h0004_0203);

        //======================================================================
        begin_test(3, "full conversion through the mux");
        vin[0*12 +: 12] = 12'h5A3;
        vin[2*12 +: 12] = 12'hFFF;
        apb_write(S_ADC, 12'h00C, 32'h0000_0203);
        apb_write(S_ADC, 12'h010, 32'h0000_0005);       // ch 0 and 2
        apb_write(S_ADC, 12'h008, 32'h0000_0001);       // IRQ on EOS
        apb_write(S_ADC, 12'h000, 32'h0000_0009);       // EN + START
        wait_eos;
        apb_read(S_ADC, 12'h020); check("DATA0", rd, 32'h8000_05A3);
        apb_read(S_ADC, 12'h028); check("DATA2", rd, 32'h8000_0FFF);

        //======================================================================
        begin_test(4, "other slots never reach the ADC");
        apb_write(S_DUMMY, 12'h010, 32'h0000_000F);     // ADC CHEN offset, slot 4
        apb_read(S_ADC, 12'h010);
        check("CHEN unchanged", rd, 32'h0000_0005);
        apb_write(5'd21, 12'h000, 32'h0000_0000);       // NEXA_APB_I2C (pruned)
        apb_read(S_ADC, 12'h000);
        check("CTRL unchanged", rd, 32'h0000_0001);

        //======================================================================
        begin_test(5, "PSLVERR through the mux, pruned slot answers PREADY");
        apb_read(S_ADC, 12'h080);
        check("unmapped -> PSLVERR", err, 1);
        apb_write(S_ADC, 12'hF00, 32'h0);
        check("write ID -> PSLVERR", err, 1);
        apb_read(5'd7, 12'h000);
        check("pruned slot PREADY", rdy, 1);
        check("pruned slot data",   rd,  0);

        //======================================================================
        begin_test(6, "IRQ line");
        check("IRQ (EOS enabled)", irq, 1);
        apb_write(S_ADC, 12'h004, 32'h0000_0001);
        wait_clk(3);
        check("IRQ cleared", irq, 0);
        apb_write(S_ADC, 12'h000, 32'h0000_0000);

        //======================================================================
        wait_clk(5);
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
        #20_000_000;
        $display("TB RESULT: FAIL (global timeout)");
        $finish;
    end

endmodule
