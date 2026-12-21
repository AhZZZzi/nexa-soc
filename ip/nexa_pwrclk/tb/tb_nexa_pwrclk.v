//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_pwrclk.v
//  Module      : tb_nexa_pwrclk
//  Description : Self-checking testbench for nexa_apb_pwrclk & nexa_pwrclk_slot
//                with HAS_ICG=1, HAS_CLK_MUX=1, HAS_PLL=1.
//                Tests ID/CAP/PSLVERR, byte strobes, PLL lock guard + glitch-free
//                clock mux switching + LOL detection, ICG clock gating & wake/scan
//                override, power domain ISO->RET->SW sequencing, reset causes
//                (POR/WDT/DBG/SW/PLL_LOL), SW reset pulse, SUB_RST, and PLIC IRQ.
//  Clock/Reset : clk = 50 MHz, pll_clk = 100 MHz, active-low rst_n
//  Version     : 1.0
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_pwrclk;

    localparam [11:0] A_CTRL       = 12'h000,
                      A_STATUS     = 12'h004,
                      A_CLK_EN     = 12'h008,
                      A_CLK_STAT   = 12'h00C,
                      A_PLL_CFG    = 12'h010,
                      A_PWR_CTRL   = 12'h014,
                      A_PWR_DLY    = 12'h018,
                      A_RST_CTRL   = 12'h01C,
                      A_RST_CAUSE  = 12'h020,
                      A_SUB_RST    = 12'h024,
                      A_IRQ_EN     = 12'h028,
                      A_IRQ_STAT   = 12'h02C,
                      A_IRQ_MASKED = 12'h030,
                      A_ID         = 12'hF00,
                      A_CAP        = 12'hF04;

    reg clk     = 1'b0;
    reg pll_clk = 1'b0;
    reg rst_n   = 1'b0;
    always #10 clk     = ~clk;       // 50 MHz
    always #5  pll_clk = ~pll_clk;   // 100 MHz

    reg  [31:0] apb_psel    = 32'd0;
    reg         apb_penable = 1'b0;
    reg         apb_pwrite  = 1'b0;
    reg  [11:0] apb_paddr   = 12'd0;
    reg  [31:0] apb_pwdata  = 32'd0;
    reg  [3:0]  apb_pstrb   = 4'hF;

    wire [31:0]      slot_pready, slot_pslverr;
    wire [32*32-1:0] slot_prdata;
    wire             pslverr = slot_pslverr[23];
    wire [31:0]      prdata  = slot_prdata[23*32 +: 32];

    reg         pll_lock     = 1'b0;
    wire        pll_en, pll_bypass;
    wire [31:0] pll_cfg;
    wire        sys_clk;
    reg  [15:0] wake_en      = 16'd0;
    wire [15:0] clk_en, gclk, sub_rst_n;
    wire [3:0]  pwr_sw, pwr_iso, pwr_ret, pd_on;
    reg  [3:0]  pwr_ack      = 4'hF;
    reg         wdt_rst_req  = 1'b0;
    reg         dbg_sys_rst  = 1'b0;
    reg         wake_evt     = 1'b0;
    wire        sw_rst, sleep, irq;

    // Behavioral external power switch ACK delay (2 clocks)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) pwr_ack <= 4'hF;
        else        pwr_ack <= pwr_sw;
    end

    // Behavioral edge counters on sys_clk & gclk[3] (CAM0)
    integer sys_edges = 0;
    integer cam0_edges = 0;
    always @(posedge sys_clk) sys_edges  <= sys_edges  + 1;
    always @(posedge gclk[3]) cam0_edges <= cam0_edges + 1;

    nexa_pwrclk_slot #(
        .NUM_SLOTS(32),
        .SLOT(23),
        .NUM_CLK(16),
        .NUM_PD(4),
        .HAS_ICG(1),
        .HAS_CLK_MUX(1),
        .HAS_PLL(1)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .apb_psel_i(apb_psel), .apb_penable_i(apb_penable), .apb_pwrite_i(apb_pwrite),
        .apb_paddr_i(apb_paddr), .apb_pwdata_i(apb_pwdata), .apb_pstrb_i(apb_pstrb),
        .apb_pready_o(slot_pready), .apb_pslverr_o(slot_pslverr), .apb_prdata_o(slot_prdata),
        .pll_clk_i(pll_clk), .pll_lock_i(pll_lock),
        .pll_en_o(pll_en), .pll_bypass_o(pll_bypass), .pll_cfg_o(pll_cfg),
        .sys_clk_o(sys_clk), .wake_en_i(wake_en),
        .clk_en_o(clk_en), .gclk_o(gclk),
        .pwr_ack_i(pwr_ack), .pwr_sw_o(pwr_sw), .pwr_iso_o(pwr_iso),
        .pwr_ret_o(pwr_ret), .pd_on_o(pd_on),
        .wdt_rst_req_i(wdt_rst_req), .dbg_sys_rst_i(dbg_sys_rst), .wake_evt_i(wake_evt),
        .sw_rst_o(sw_rst), .sub_rst_n_o(sub_rst_n), .sleep_o(sleep), .irq_o(irq)
    );

    integer err_cnt = 0;
    integer chk_cnt = 0;
    integer test_id = 0;

    task check_eq;
        input [31:0] got;
        input [31:0] exp;
        input [8*36-1:0] msg;
        begin
            chk_cnt = chk_cnt + 1;
            if (got !== exp) begin
                err_cnt = err_cnt + 1;
                $display("[FAIL][T%0d] %0s: got=0x%08h exp=0x%08h", test_id, msg, got, exp);
            end
        end
    endtask

    reg [31:0] rdat;
    reg        rerr;

    task apb_wr;
        input [11:0] addr;
        input [31:0] data;
        input [3:0]  strb;
        begin
            @(posedge clk);
            apb_psel    <= (32'd1 << 23);
            apb_penable <= 1'b0;
            apb_pwrite  <= 1'b1;
            apb_paddr   <= addr;
            apb_pwdata  <= data;
            apb_pstrb   <= strb;
            @(posedge clk);
            apb_penable <= 1'b1;
            @(posedge clk);
            rerr         = pslverr;
            apb_psel    <= 32'd0;
            apb_penable <= 1'b0;
            apb_pwrite  <= 1'b0;
            #1;
        end
    endtask

    task apb_rd;
        input [11:0] addr;
        begin
            @(posedge clk);
            apb_psel    <= (32'd1 << 23);
            apb_penable <= 1'b0;
            apb_pwrite  <= 1'b0;
            apb_paddr   <= addr;
            apb_pstrb   <= 4'hF;
            @(posedge clk);
            apb_penable <= 1'b1;
            @(posedge clk);
            rdat         = prdata;
            rerr         = pslverr;
            apb_psel    <= 32'd0;
            apb_penable <= 1'b0;
        end
    endtask

    integer c0, c1, sw_cnt;

    initial begin
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        repeat (4) @(posedge clk);

        // ---- T1: ID / CAP / reset / byte strobes / PSLVERR ----
        test_id = 1;
        apb_rd(A_ID);        check_eq(rdat, 32'h5043_0101, "ID");
        apb_rd(A_CAP);       check_eq(rdat, 32'h001F_0410, "CAP (16clk,4pd,all features)");
        apb_rd(A_CLK_EN);    check_eq(rdat, 32'h0000_FFFF, "CLK_EN reset");
        apb_rd(A_RST_CAUSE); check_eq(rdat, 32'h0000_0001, "RST_CAUSE=POR");
        apb_wr(A_ID, 32'h1, 4'hF); check_eq(rerr, 1, "RO ID write PSLVERR");
        apb_rd(12'h050);           check_eq(rerr, 1, "unmapped read PSLVERR");
        apb_rd(12'h002);           check_eq(rerr, 1, "unaligned read PSLVERR");

        apb_wr(A_PLL_CFG, 32'h1234_5678, 4'hF);
        apb_wr(A_PLL_CFG, 32'h00AA_0000, 4'b0100);
        apb_rd(A_PLL_CFG); check_eq(rdat, 32'h12AA_5678, "PLL_CFG byte strobe");
        check_eq(pll_cfg, 32'h12AA_5678, "pll_cfg_o");

        // ---- T2: PLL enable + lock guard + glitch-free mux + LOL ----
        test_id = 2;
        apb_wr(A_IRQ_EN, 32'hF, 4'hF);
        // Try selecting PLL before it locks -> must stay on ref clk!
        apb_wr(A_CTRL, 32'h5, 4'hF);    // PLL_EN=1, BYPASS=0, CLK_SEL=1
        repeat (6) @(posedge clk);
        apb_rd(A_STATUS);
        check_eq(rdat[2:0], 3'b000, "PLL not locked -> stays on ref clk");
        check_eq(pll_en,     1'b1, "pll_en_o");
        check_eq(pll_bypass, 1'b0, "pll_bypass_o");

        // Now PLL locks -> mux switches to 100 MHz pll_clk & fires IRQ_STAT[0]
        pll_lock = 1'b1;
        repeat (10) @(posedge clk);
        apb_rd(A_STATUS);   check_eq(rdat[2:0], 3'b111, "PLL locked + mux on PLL");
        apb_rd(A_IRQ_STAT); check_eq(rdat[0],   1'b1,   "IRQ PLL_LOCK");
        check_eq(irq, 1'b1, "irq high");

        // Compare edge rate (2x edges per ref clk)
        c0 = sys_edges;
        repeat (10) @(posedge clk);
        c1 = sys_edges - c0;
        chk_cnt = chk_cnt + 1;
        if (c1 < 18 || c1 > 22) begin
            err_cnt = err_cnt + 1;
            $display("[FAIL][T2] expected ~20 sys_clk edges in 10 ref clks, got %0d", c1);
        end

        // Loss of lock -> switches safely back to ref clk + sets LOL & RST_CAUSE[4]
        pll_lock = 1'b0;
        repeat (8) @(posedge clk);
        apb_rd(A_STATUS);    check_eq(rdat[2:0], 3'b000, "LOL switched back to ref");
        apb_rd(A_IRQ_STAT);  check_eq(rdat[1],   1'b1,   "IRQ PLL_LOL");
        apb_rd(A_RST_CAUSE); check_eq(rdat[4],   1'b1,   "RST_CAUSE PLL_LOL");
        apb_wr(A_CTRL,     32'h2, 4'hF);    // PLL_EN=0, BYPASS=1
        apb_wr(A_IRQ_STAT, 32'hF, 4'hF);

        // ---- T3: ICG clock gating + bus wake + scan override ----
        test_id = 3;
        apb_wr(A_CLK_EN, 32'hFFF7, 4'hF);   // gate bit 3 (CAM0)
        repeat (2) @(posedge clk);
        c0 = cam0_edges;
        repeat (8) @(posedge clk);
        check_eq(cam0_edges - c0, 0, "gclk[3] stopped when CLK_EN[3]=0");

        // Bus wake override turns gclk[3] back on without modifying CLK_EN
        wake_en[3] = 1'b1;
        apb_rd(A_CLK_STAT); check_eq(rdat[3], 1'b1, "CLK_STAT reflects wake_en");
        c0 = cam0_edges;
        repeat (6) @(posedge clk);
        chk_cnt = chk_cnt + 1;
        if ((cam0_edges - c0) < 4) begin
            err_cnt = err_cnt + 1;
            $display("[FAIL][T3] gclk[3] did not wake on wake_en");
        end
        wake_en[3] = 1'b0;
        repeat (2) @(posedge clk);

        // Scan test override enables all gated clocks
        apb_wr(A_CTRL, 32'h12, 4'hF);   // SCAN_TEST_EN=1
        c0 = cam0_edges;
        repeat (6) @(posedge clk);
        chk_cnt = chk_cnt + 1;
        if ((cam0_edges - c0) < 4) begin
            err_cnt = err_cnt + 1;
            $display("[FAIL][T3] gclk[3] did not enable on SCAN_TEST_EN");
        end
        apb_wr(A_CTRL,   32'h2,    4'hF);
        apb_wr(A_CLK_EN, 32'hFFFF, 4'hF);

        // ---- T4: Power domain sequencer (ISO -> RET -> SW off / reverse) ----
        test_id = 4;
        apb_wr(A_PWR_DLY,  32'd2,         4'hF);
        apb_wr(A_PWR_CTRL, 32'h0004_000B, 4'hF);    // power down domain 2 (CAM0) with RET=1
        @(posedge pwr_iso[2]);
        check_eq(pwr_ret[2], 1'b0, "ISO rises before RET");
        check_eq(pwr_sw[2],  1'b1, "ISO rises before SW off");
        @(posedge pwr_ret[2]);
        check_eq(pwr_sw[2],  1'b1, "RET rises before SW off");
        @(negedge pwr_sw[2]);
        repeat (8) @(posedge clk);
        apb_rd(A_STATUS);
        check_eq(rdat[7:4],   4'b1011, "PD_ON[2]=0");
        check_eq(rdat[11:8],  4'b0100, "PD_ISO[2]=1");
        check_eq(rdat[15:12], 4'b0100, "PD_RET[2]=1");
        apb_rd(A_IRQ_STAT); check_eq(rdat[2], 1'b1, "IRQ PWR_DONE");
        apb_wr(A_IRQ_STAT, 32'hF, 4'hF);

        // Power back up domain 2 (CAM0): SW on -> wait ack -> RET off -> ISO off
        apb_wr(A_PWR_CTRL, 32'h0004_000F, 4'hF);
        @(posedge pwr_sw[2]);
        check_eq(pwr_ret[2], 1'b1, "SW rises before RET off");
        check_eq(pwr_iso[2], 1'b1, "SW rises before ISO off");
        @(negedge pwr_ret[2]);
        check_eq(pwr_iso[2], 1'b1, "RET drops before ISO off");
        @(negedge pwr_iso[2]);
        repeat (4) @(posedge clk);
        apb_rd(A_STATUS); check_eq(rdat[7:4], 4'b1111, "PD_ON[2]=1 restored");
        apb_wr(A_IRQ_STAT, 32'hF, 4'hF);

        // ---- T5: Reset cause, SW reset pulse, SUB_RST, and wake IRQ ----
        test_id = 5;
        @(negedge clk); wdt_rst_req = 1'b1; @(posedge clk); #1; wdt_rst_req = 1'b0;
        @(negedge clk); dbg_sys_rst = 1'b1; @(posedge clk); #1; dbg_sys_rst = 1'b0;
        @(negedge clk); wake_evt    = 1'b1; repeat (3) @(posedge clk); #1; wake_evt = 1'b0;
        repeat (2) @(posedge clk);
        apb_rd(A_IRQ_STAT); check_eq(rdat[3], 1'b1, "WAKE IRQ");

        // Wrong reset key must NOT trigger sw_rst
        apb_wr(A_RST_CTRL, 32'h1234_5678, 4'hF);
        check_eq(sw_rst, 1'b0, "wrong key ignored");

        // Valid magic key pulses sw_rst for RST_PULSE=8 clks
        apb_wr(A_RST_CTRL, 32'hA55A_0001, 4'hF);
        sw_cnt = 0;
        if (sw_rst) sw_cnt = sw_cnt + 1;
        repeat (11) begin
            @(posedge clk); #1;
            if (sw_rst) sw_cnt = sw_cnt + 1;
        end
        check_eq(sw_cnt, 8, "sw_rst pulse width");
        apb_rd(A_RST_CAUSE); check_eq(rdat[3:0], 4'b1111, "POR|WDT|SW|DBG causes");
        apb_wr(A_RST_CAUSE, 32'h1F, 4'hF);
        apb_rd(A_RST_CAUSE); check_eq(rdat, 32'd0, "RST_CAUSE W1C cleared");

        // WDT_RST_EN=1 propagates wdt_rst_req_i into stretched sw_rst pulse
        apb_wr(A_CTRL, 32'h22, 4'hF);   // PLL_BYPASS=1, WDT_RST_EN=1
        @(negedge clk); wdt_rst_req = 1'b1; @(posedge clk); #1; wdt_rst_req = 1'b0;
        sw_cnt = 0;
        if (sw_rst) sw_cnt = sw_cnt + 1;
        repeat (11) begin
            @(posedge clk); #1;
            if (sw_rst) sw_cnt = sw_cnt + 1;
        end
        check_eq(sw_cnt, 8, "WDT_RST_EN pulse width");
        apb_rd(A_RST_CAUSE); check_eq(rdat[1], 1'b1, "WDT cause set");
        apb_wr(A_RST_CAUSE, 32'h1F, 4'hF);
        apb_wr(A_CTRL,      32'h2,  4'hF);

        // Per-domain SUB_RST + SLEEP
        apb_wr(A_SUB_RST, 32'h0005, 4'hF);
        check_eq(sub_rst_n, 16'hFFFA, "sub_rst_n_o[0,2]=0");
        apb_wr(A_SUB_RST, 32'h0000, 4'hF);
        check_eq(sub_rst_n, 16'hFFFF, "sub_rst_n_o released");

        apb_wr(A_CTRL, 32'hA, 4'hF);    // SLEEP_REQ=1
        check_eq(sleep, 1'b1, "sleep_o=1");

        $display("----------------------------------------------");
        $display(" checks : %0d   errors : %0d", chk_cnt, err_cnt);
        if (err_cnt == 0) $display("TB RESULT: PASS - nexa_apb_pwrclk");
        else              $display("TB RESULT: FAIL - nexa_apb_pwrclk");
        $finish;
    end

endmodule
