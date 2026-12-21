//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_loopsync.v
//  Module      : tb_nexa_loopsync
//  Description : Self-checking testbench for nexa_apb_loopsync + nexa_loopsync_core.
//                Tests: ID/CAP/PSLVERR/byte strobes, internal loopback self-test,
//                internal period timer + 1:(SUB_DIV+1) sub_trig_o + IRQ/W1C,
//                external DRDY rising/falling + deglitch holdoff, failover mode,
//                pipeline latency profiler (LAST_LAT/MAX_LAT), overrun, CLR_STATS.
//  Version     : 1.0
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_loopsync;

    localparam [11:0] A_CTRL        = 12'h000,
                      A_STATUS      = 12'h004,
                      A_IRQ_EN      = 12'h008,
                      A_IRQ_MASKED  = 12'h00C,
                      A_PERIOD      = 12'h010,
                      A_TMO_CFG     = 12'h014,
                      A_HOLDOFF_CFG = 12'h018,
                      A_LOOP_CNT    = 12'h01C,
                      A_LAT_STAT    = 12'h020,
                      A_OVR_CNT     = 12'h024,
                      A_ID          = 12'hF00,
                      A_CAP         = 12'hF04;

    localparam [31:0] CTRL_EN            = 32'h0000_0001,
                      CTRL_MODE_INT      = 32'h0000_0000,
                      CTRL_MODE_EXT      = 32'h0000_0002,
                      CTRL_MODE_FAILOVER = 32'h0000_0004,
                      CTRL_SRC1          = 32'h0000_0010,
                      CTRL_POL_FALL      = 32'h0000_0040,
                      CTRL_LOOPBACK      = 32'h0000_0080,
                      CTRL_SW_TRIG       = 32'h0000_0100,
                      CTRL_CLR_STATS     = 32'h0000_0200;

    reg         clk, rst_n;
    reg         psel, penable, pwrite;
    reg  [11:0] paddr;
    reg  [31:0] pwdata;
    reg  [3:0]  pstrb;
    wire [31:0] prdata;
    wire        pready, pslverr;

    reg  [1:0]  drdy_i;
    reg         done_i;
    wire        loop_trig_o, sub_trig_o, irq_o;

    nexa_apb_loopsync #(
        .CLK_HZ      (50_000_000),
        .NUM_SRC     (2),
        .CNT_W       (20),
        .LAT_W       (16),
        .HAS_PROF    (1),
        .HAS_SUB_DIV (1),
        .HAS_LOOP    (1)
    ) dut (
        .clk         (clk),
        .rst_n       (rst_n),
        .psel        (psel),
        .penable     (penable),
        .pwrite      (pwrite),
        .paddr       (paddr),
        .pwdata      (pwdata),
        .pstrb       (pstrb),
        .prdata      (prdata),
        .pready      (pready),
        .pslverr     (pslverr),
        .drdy_i      (drdy_i),
        .done_i      (done_i),
        .loop_trig_o (loop_trig_o),
        .sub_trig_o  (sub_trig_o),
        .irq_o       (irq_o)
    );

    initial clk = 1'b0;
    always #10 clk = ~clk;

    integer err_cnt = 0;

    integer trig_cnt, sub_cnt;
    reg     track_trigs;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            trig_cnt <= 0;
            sub_cnt  <= 0;
        end else if (track_trigs) begin
            if (loop_trig_o) trig_cnt <= trig_cnt + 1;
            if (sub_trig_o)  sub_cnt  <= sub_cnt + 1;
        end
    end

    task chk;
        input            cond;
        input [8*64-1:0] msg;
        begin
            if (!cond) begin
                $display("FAIL @ %0t : %0s", $time, msg);
                err_cnt = err_cnt + 1;
            end
        end
    endtask

    task apb_wr;
        input [11:0] addr;
        input [31:0] data;
        input [3:0]  strb;
        input        exp_err;
        begin
            @(posedge clk); #1;
            psel    = 1'b1;
            penable = 1'b0;
            pwrite  = 1'b1;
            paddr   = addr;
            pwdata  = data;
            pstrb   = strb;
            @(posedge clk); #1;
            penable = 1'b1;
            while (!pready) @(posedge clk);
            if (pslverr !== exp_err) begin
                $display("FAIL PSLVERR wr addr=%03x exp=%b got=%b", addr, exp_err, pslverr);
                err_cnt = err_cnt + 1;
            end
            @(posedge clk); #1;
            psel    = 1'b0;
            penable = 1'b0;
            pwrite  = 1'b0;
        end
    endtask

    task apb_rd;
        input  [11:0] addr;
        input         exp_err;
        output [31:0] data;
        begin
            @(posedge clk); #1;
            psel    = 1'b1;
            penable = 1'b0;
            pwrite  = 1'b0;
            paddr   = addr;
            pwdata  = 32'd0;
            pstrb   = 4'hF;
            @(posedge clk); #1;
            penable = 1'b1;
            while (!pready) @(posedge clk);
            data = prdata;
            if (pslverr !== exp_err) begin
                $display("FAIL PSLVERR rd addr=%03x exp=%b got=%b", addr, exp_err, pslverr);
                err_cnt = err_cnt + 1;
            end
            @(posedge clk); #1;
            psel    = 1'b0;
            penable = 1'b0;
        end
    endtask

    reg [31:0] r;

    initial begin
        psel        = 1'b0;
        penable     = 1'b0;
        pwrite      = 1'b0;
        paddr       = 12'd0;
        pwdata      = 32'd0;
        pstrb       = 4'hF;
        drdy_i      = 2'b00;
        done_i      = 1'b0;
        track_trigs = 1'b0;
        rst_n       = 1'b0;
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // 1. ID, CAP, PSLVERR, byte strobes
        apb_rd(A_ID,  1'b0, r);
        chk(r == 32'h4C53_0101, "ID mismatch");
        apb_rd(A_CAP, 1'b0, r);
        chk(r[7:0]   == 8'd2,  "CAP NUM_SRC=2");
        chk(r[15:8]  == 8'd20, "CAP CNT_W=20");
        chk(r[23:16] == 8'd16, "CAP LAT_W=16");
        chk(r[26:24] == 3'b111,"CAP feature flags");

        apb_wr(A_ID,         32'h1, 4'hF, 1'b1);
        apb_wr(A_IRQ_MASKED, 32'h1, 4'hF, 1'b1);
        apb_wr(A_LOOP_CNT,   32'h1, 4'hF, 1'b1);
        apb_wr(A_LAT_STAT,   32'h1, 4'hF, 1'b1);
        apb_wr(A_OVR_CNT,    32'h1, 4'hF, 1'b1);
        apb_wr(12'h002,      32'h0, 4'hF, 1'b1); // unaligned
        apb_wr(12'h0F0,      32'h0, 4'hF, 1'b1); // unmapped

        apb_wr(A_PERIOD, 32'h0001_0009, 4'b0001, 1'b0); // byte0 only -> low byte changes from 50M/1000-1 = 0xC34F to 0x09
        apb_rd(A_PERIOD, 1'b0, r);
        chk(r[7:0] == 8'h09 && r[15:8] == 8'hC3, "PERIOD byte0 strobe");

        // 2. Internal loopback + CLR_STATS + SW_TRIG
        apb_wr(A_CTRL, CTRL_CLR_STATS, 4'hF, 1'b0);
        apb_wr(A_CTRL, CTRL_EN | CTRL_MODE_EXT | CTRL_LOOPBACK | CTRL_SW_TRIG, 4'hF, 1'b0);
        repeat (6) @(posedge clk);
        apb_rd(A_LOOP_CNT, 1'b0, r);
        chk(r == 32'd1, "loopback SW_TRIG LOOP_CNT==1");
        apb_rd(A_LAT_STAT, 1'b0, r);
        chk(r[15:0] == 16'd2 && r[31:16] == 16'd2, "loopback latency == 2 cycles");
        apb_rd(A_STATUS, 1'b0, r);
        chk(r[8] && r[9] && r[10], "SW_TRIG sticky events");
        apb_wr(A_STATUS, 32'h0000_1F00, 4'hF, 1'b0); // clear sticky

        // 3. Internal periodic timer (PERIOD=9 -> 10 clks/tick, SUB_DIV=3 -> 4:1) + IRQ
        apb_wr(A_CTRL, CTRL_CLR_STATS, 4'hF, 1'b0);
        apb_wr(A_PERIOD, 32'd9, 4'hF, 1'b0);
        apb_wr(A_HOLDOFF_CFG, 32'h0003_0000, 4'hF, 1'b0); // SUB_DIV=3
        apb_wr(A_IRQ_EN, 32'h04, 4'hF, 1'b0); // SUB_EVT IRQ
        track_trigs = 1'b1;
        apb_wr(A_CTRL, CTRL_EN | CTRL_MODE_INT | CTRL_LOOPBACK, 4'hF, 1'b0);
        repeat (42) @(posedge clk);
        track_trigs = 1'b0;
        apb_wr(A_CTRL, 32'd0, 4'hF, 1'b0);
        chk(trig_cnt == 4, "INT timer 4 triggers in 40 clks");
        chk(sub_cnt == 1,  "SUB_DIV=3 produced 1 sub_trig");
        @(posedge clk);
        chk(irq_o == 1'b1, "SUB_EVT IRQ asserted");
        apb_wr(A_STATUS, 32'h0000_1F00, 4'hF, 1'b0);
        @(posedge clk); @(posedge clk);
        chk(irq_o == 1'b0, "IRQ cleared by W1C");
        apb_wr(A_IRQ_EN, 32'd0, 4'hF, 1'b0);

        // 4. External DRDY rising edge + deglitch HOLDOFF + falling edge on SRC1 + real done_i profiler
        apb_wr(A_CTRL, CTRL_CLR_STATS, 4'hF, 1'b0);
        apb_wr(A_HOLDOFF_CFG, 32'h0000_000F, 4'hF, 1'b0); // holdoff=15 clks, SUB_DIV=0
        apb_wr(A_TMO_CFG, 32'd0, 4'hF, 1'b0);
        apb_wr(A_STATUS, 32'h0000_1F00, 4'hF, 1'b0);
        trig_cnt = 0;
        track_trigs = 1'b1;
        apb_wr(A_CTRL, CTRL_EN | CTRL_MODE_EXT, 4'hF, 1'b0); // SRC0 rising

        // Pulse 1 (real DRDY)
        @(posedge clk); drdy_i[0] = 1'b1;
        repeat (2) @(posedge clk); drdy_i[0] = 1'b0;
        // Catch 1-clock loop_trig_o first (with timeout guard), then send bounce inside holdoff=15
        begin : wait_trig4
            integer w;
            w = 0;
            while (!loop_trig_o && w < 50) begin
                @(posedge clk);
                w = w + 1;
            end
            chk(w < 50, "DRDY rising trigger timeout");
        end
        // Bounce at +3..+5 clks after trigger (inside holdoff=15 -> ignored!)
        repeat (2) @(posedge clk); drdy_i[0] = 1'b1;
        repeat (2) @(posedge clk); drdy_i[0] = 1'b0;
        // Send done_i at 9 clks after loop_trig_o (latency from fire_w to done_i sample = 10)
        repeat (4) @(posedge clk);
        done_i = 1'b1; @(posedge clk); done_i = 1'b0;
        repeat (8) @(posedge clk);
        track_trigs = 1'b0;
        chk(trig_cnt == 1, "holdoff filtered bounce pulse");
        apb_rd(A_LAT_STAT, 1'b0, r);
        chk(r[15:0] == 16'd10 && r[31:16] == 16'd10, "external done latency == 10");

        // Falling edge on SRC1
        apb_wr(A_CTRL, 32'd0, 4'hF, 1'b0);
        drdy_i[1] = 1'b1;
        repeat (4) @(posedge clk);
        apb_wr(A_HOLDOFF_CFG, 32'd0, 4'hF, 1'b0);
        apb_wr(A_CTRL, CTRL_EN | CTRL_MODE_EXT | CTRL_SRC1 | CTRL_POL_FALL, 4'hF, 1'b0);
        trig_cnt = 0;
        track_trigs = 1'b1;
        @(posedge clk); drdy_i[1] = 1'b0; // falling edge
        repeat (5) @(posedge clk);
        track_trigs = 1'b0;
        chk(trig_cnt == 1, "SRC1 falling edge triggered");

        // 5. Overrun test (second trigger while still inflight)
        // Currently inflight_q==1 from SRC1 falling edge without done_i!
        drdy_i[1] = 1'b1;
        repeat (4) @(posedge clk);
        drdy_i[1] = 1'b0; // second trigger -> OVERRUN!
        repeat (5) @(posedge clk);
        apb_rd(A_OVR_CNT, 1'b0, r);
        chk(r == 32'd1, "OVR_CNT == 1");
        apb_rd(A_STATUS, 1'b0, r);
        chk(r[11], "OVR_ERR sticky set");

        // 6. Failover mode (TMO_CFG=12, PERIOD=9 -> auto-triggers if DRDY silent, clears FAILOVER_ACT when DRDY returns)
        apb_wr(A_CTRL, CTRL_CLR_STATS, 4'hF, 1'b0);
        apb_wr(A_STATUS, 32'h0000_1F00, 4'hF, 1'b0);
        apb_wr(A_TMO_CFG, 32'd12, 4'hF, 1'b0);
        apb_wr(A_PERIOD, 32'd9, 4'hF, 1'b0);
        trig_cnt = 0;
        track_trigs = 1'b1;
        apb_wr(A_CTRL, CTRL_EN | CTRL_MODE_FAILOVER | CTRL_LOOPBACK, 4'hF, 1'b0);
        repeat (25) @(posedge clk);
        track_trigs = 1'b0;
        chk(trig_cnt >= 2, "Failover auto-generated triggers");
        apb_rd(A_STATUS, 1'b0, r);
        chk(r[2] && r[12], "FAILOVER_ACT and TMO_ERR asserted");

        // Restore external DRDY[0]
        drdy_i[0] = 1'b1;
        repeat (5) @(posedge clk);
        drdy_i[0] = 1'b0;
        apb_rd(A_STATUS, 1'b0, r);
        chk(!r[2], "FAILOVER_ACT cleared when DRDY resumed");

        if (err_cnt == 0) begin
            $display("PASS: tb_nexa_loopsync (all tests passed)");
        end else begin
            $display("FAIL: tb_nexa_loopsync (%0d errors)", err_cnt);
        end
        $finish;
    end

endmodule
