//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_i2c.v
//  Module      : tb_nexa_i2c
//  Description : Self-checking testbench for nexa_apb_i2c and nexa_i2c_slot.
//                Covers ID/CAP/PSLVERR, byte strobes, single/multi-byte writes,
//                repeated-START burst reads, clock stretching, NACK + auto-STOP
//                + TX abort drain, 9-clock bus recovery, SCL timeout, internal
//                loopback, FIFO overrun/flush, and PLIC interrupts.
//  Clock/Reset : 50 MHz system clock (CLK_HZ = 50_000_000), active-low rst_n
//  Version     : 1.0
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_i2c;

    localparam [11:0] A_CTRL       = 12'h000,
                      A_STATUS     = 12'h004,
                      A_IRQ_EN     = 12'h008,
                      A_IRQ_MASKED = 12'h00C,
                      A_CMD_DATA   = 12'h010,
                      A_RX_PEEK    = 12'h014,
                      A_CLK_DIV    = 12'h018,
                      A_TMO_CFG    = 12'h01C,
                      A_FIFO_CTRL  = 12'h020,
                      A_FIFO_LVL   = 12'h024,
                      A_ID         = 12'hF00,
                      A_CAP        = 12'hF04;

    localparam [31:0] CMD_RD    = 32'h0100,
                      CMD_START = 32'h0200,
                      CMD_STOP  = 32'h0400;

    localparam [6:0] SLV_ADDR = 7'h76;

    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #10 clk = ~clk;      // 50 MHz

    // APB bus
    reg  [31:0] apb_psel    = 32'd0;
    reg         apb_penable = 1'b0;
    reg         apb_pwrite  = 1'b0;
    reg  [11:0] apb_paddr   = 12'd0;
    reg  [31:0] apb_pwdata  = 32'd0;
    reg  [3:0]  apb_pstrb   = 4'hF;

    wire [31:0]     slot_pready, slot_pslverr;
    wire [32*32-1:0] slot_prdata;
    wire            pready  = slot_pready[21];
    wire            pslverr = slot_pslverr[21];
    wire [31:0]     prdata  = slot_prdata[21*32 +: 32];

    wire m_scl_oe, m_sda_oe, s_scl_oe, s_sda_oe;
    wire irq;

    reg  force_scl_low  = 1'b0;
    reg  force_sda_low  = 1'b0;
    reg  [15:0] slv_stretch = 16'd0;
    reg  slv_nack_data      = 1'b0;

    wire scl_bus = ~(m_scl_oe | s_scl_oe | force_scl_low);
    wire sda_bus = ~(m_sda_oe | s_sda_oe | force_sda_low);

    nexa_i2c_slot #(
        .NUM_SLOTS(32),
        .SLOT(21),
        .CLK_HZ(50_000_000),
        .FIFO_AW(3),
        .HAS_TMO(1),
        .HAS_LOOP(1)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .apb_psel_i(apb_psel), .apb_penable_i(apb_penable), .apb_pwrite_i(apb_pwrite),
        .apb_paddr_i(apb_paddr), .apb_pwdata_i(apb_pwdata), .apb_pstrb_i(apb_pstrb),
        .apb_pready_o(slot_pready), .apb_pslverr_o(slot_pslverr), .apb_prdata_o(slot_prdata),
        .scl_oe_o(m_scl_oe), .sda_oe_o(m_sda_oe), .scl_i(scl_bus), .sda_i(sda_bus),
        .irq_o(irq)
    );

    tb_nexa_i2c_slave #(.DEV_ADDR(SLV_ADDR)) u_slave (
        .clk(clk), .rst_n(rst_n),
        .scl_i(scl_bus), .sda_i(sda_bus),
        .scl_oe_o(s_scl_oe), .sda_oe_o(s_sda_oe),
        .stretch_cycles_i(slv_stretch), .nack_data_i(slv_nack_data)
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
            apb_psel    <= (32'd1 << 21);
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
        end
    endtask

    task apb_rd;
        input [11:0] addr;
        begin
            @(posedge clk);
            apb_psel    <= (32'd1 << 21);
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

    task wait_idle;
        input integer max_clks;
        integer n;
        begin
            n = 0;
            apb_rd(A_STATUS);
            while ((rdat & 32'h1) && n < max_clks) begin
                repeat (10) @(posedge clk);
                apb_rd(A_STATUS);
                n = n + 10;
            end
            if (rdat & 32'h1) begin
                err_cnt = err_cnt + 1;
                $display("[FAIL][T%0d] timeout waiting for I2C idle, status=0x%08h", test_id, rdat);
            end
        end
    endtask

    initial begin
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        repeat (3) @(posedge clk);

        // ---- T1: ID / CAP / reset / byte strobes / PSLVERR ----
        test_id = 1;
        apb_rd(A_ID);  check_eq(rdat, 32'h4932_0101, "ID"); check_eq(rerr, 0, "ID rerr");
        apb_rd(A_CAP); check_eq(rdat, 32'h001F_0303, "CAP (50MHz->DIV_RST=31)");
        apb_rd(A_CLK_DIV); check_eq(rdat, 32'd31, "DIV reset");
        apb_rd(A_CTRL);    check_eq(rdat, 32'h2,  "CTRL reset (AUTO_STOP=1)");
        apb_wr(A_ID, 32'h1234, 4'hF); check_eq(rerr, 1, "RO ID write PSLVERR");
        apb_rd(12'h044);              check_eq(rerr, 1, "unmapped read PSLVERR");
        apb_rd(12'h002);              check_eq(rerr, 1, "unaligned read PSLVERR");
        // Byte strobe test on CLK_DIV
        apb_wr(A_CLK_DIV, 32'h0000_1234, 4'hF);
        apb_wr(A_CLK_DIV, 32'h0000_AA55, 4'b0001);
        apb_rd(A_CLK_DIV); check_eq(rdat, 32'h0000_1255, "CLK_DIV byte strobe");

        // Fast simulation divider (DIV=3 -> clamped floor, 16 clks/bit)
        apb_wr(A_CLK_DIV, 32'd1, 4'hF);      // test clamp to >= 3
        apb_wr(A_CTRL, 32'h3, 4'hF);         // EN=1, AUTO_STOP_NACK=1

        // ---- T2: Single & Multi-byte write + Repeated-START burst read ----
        test_id = 2;
        apb_rd(A_STATUS); check_eq(rdat[7:6], 2'b11, "bus idle SCL=1 SDA=1");

        // Write 3 bytes to register 0x10..0x12: 0xAA, 0x55, 0xC3
        apb_wr(A_CMD_DATA, CMD_START | ({SLV_ADDR, 1'b0}), 4'hF);
        apb_wr(A_CMD_DATA, 32'h10,                         4'hF);
        apb_wr(A_CMD_DATA, 32'hAA,                         4'hF);
        apb_wr(A_CMD_DATA, 32'h55,                         4'hF);
        apb_wr(A_CMD_DATA, CMD_STOP  | 32'hC3,             4'hF);
        wait_idle(20000);
        apb_rd(A_STATUS);
        check_eq(rdat[9:8], 2'b01, "WR DONE=1 NACK=0");
        apb_wr(A_STATUS, 32'h0100, 4'hF);   // W1C DONE

        // Read back chip ID at 0xD0 using Repeated START
        apb_wr(A_CMD_DATA, CMD_START | ({SLV_ADDR, 1'b0}), 4'hF);
        apb_wr(A_CMD_DATA, 32'hD0,                         4'hF);
        apb_wr(A_CMD_DATA, CMD_START | ({SLV_ADDR, 1'b1}), 4'hF);
        apb_wr(A_CMD_DATA, CMD_RD | CMD_STOP,              4'hF);
        wait_idle(20000);
        apb_rd(A_FIFO_LVL); check_eq(rdat, 32'h0100, "RX_CNT=1");
        apb_rd(A_RX_PEEK);  check_eq(rdat, 32'h0000_0058, "RX_PEEK 0xD0=0x58");
        apb_rd(A_CMD_DATA); check_eq(rdat, 32'h0000_0058, "RX_POP  0xD0=0x58");
        apb_rd(A_CMD_DATA); check_eq(rdat[31], 1'b1, "RX_EMPTY after pop");
        apb_wr(A_STATUS, 32'h0100, 4'hF);

        // Read back 3 written bytes from 0x10..0x12 with PLIC IRQ enabled
        apb_wr(A_FIFO_CTRL, 32'h0000_0003, 4'hF);   // RX_TRIG = 3
        apb_wr(A_IRQ_EN,    32'h0000_0009, 4'hF);   // DONE | RX_THR
        apb_wr(A_CMD_DATA, CMD_START | ({SLV_ADDR, 1'b0}), 4'hF);
        apb_wr(A_CMD_DATA, 32'h10,                         4'hF);
        apb_wr(A_CMD_DATA, CMD_START | ({SLV_ADDR, 1'b1}), 4'hF);
        apb_wr(A_CMD_DATA, CMD_RD,                         4'hF);
        apb_wr(A_CMD_DATA, CMD_RD,                         4'hF);
        apb_wr(A_CMD_DATA, CMD_RD | CMD_STOP,              4'hF);
        wait_idle(20000);
        repeat (2) @(posedge clk);
        check_eq(irq, 1'b1, "IRQ asserted on DONE + RX_THR");
        apb_rd(A_IRQ_MASKED); check_eq(rdat[3:0], 4'b1001, "IRQ_MASKED bits");
        apb_rd(A_CMD_DATA); check_eq(rdat[7:0], 8'hAA, "burst rd[0]");
        apb_rd(A_CMD_DATA); check_eq(rdat[7:0], 8'h55, "burst rd[1]");
        apb_rd(A_CMD_DATA); check_eq(rdat[7:0], 8'hC3, "burst rd[2]");
        apb_wr(A_STATUS, 32'h0100, 4'hF);
        apb_wr(A_IRQ_EN, 32'd0,    4'hF);
        repeat (2) @(posedge clk);
        check_eq(irq, 1'b0, "IRQ cleared");

        // ---- T3: Clock stretching by slave ----
        test_id = 3;
        slv_stretch = 16'd40;
        apb_wr(A_CMD_DATA, CMD_START | ({SLV_ADDR, 1'b0}), 4'hF);
        apb_wr(A_CMD_DATA, 32'hD0,                         4'hF);
        apb_wr(A_CMD_DATA, CMD_START | ({SLV_ADDR, 1'b1}), 4'hF);
        apb_wr(A_CMD_DATA, CMD_RD | CMD_STOP,              4'hF);
        wait_idle(30000);
        slv_stretch = 16'd0;
        apb_rd(A_CMD_DATA); check_eq(rdat[7:0], 8'h58, "read with clock stretch");
        apb_wr(A_STATUS, 32'h0100, 4'hF);

        // ---- T4: Address NACK + AUTO_STOP + TX FIFO drain ----
        test_id = 4;
        apb_wr(A_CMD_DATA, CMD_START | ({7'h33, 1'b0}), 4'hF);  // wrong address
        apb_wr(A_CMD_DATA, 32'hDE,                      4'hF);  // should be drained!
        apb_wr(A_CMD_DATA, CMD_STOP | 32'hAD,           4'hF);  // should be drained!
        wait_idle(20000);
        apb_rd(A_STATUS);
        check_eq(rdat[9], 1'b1, "NACK_ERR set");
        check_eq(rdat[2], 1'b1, "TX FIFO drained on NACK");
        apb_wr(A_STATUS, 32'h0200, 4'hF);

        // ---- T5: Data NACK ----
        test_id = 5;
        slv_nack_data = 1'b1;
        apb_wr(A_CMD_DATA, CMD_START | ({SLV_ADDR, 1'b0}), 4'hF);
        apb_wr(A_CMD_DATA, 32'h20,                         4'hF);
        wait_idle(20000);
        slv_nack_data = 1'b0;
        apb_rd(A_STATUS); check_eq(rdat[9], 1'b1, "data NACK_ERR");
        apb_wr(A_STATUS, 32'h0200, 4'hF);

        // ---- T6: 9-clock bus recovery & SCL stretch timeout ----
        test_id = 6;
        apb_wr(A_CTRL, 32'hB, 4'hF);    // EN=1, AUTO_STOP=1, BUS_REC=1
        wait_idle(20000);
        apb_rd(A_STATUS); check_eq(rdat[8], 1'b1, "BUS_REC DONE");
        apb_wr(A_STATUS, 32'h0100, 4'hF);

        // Timeout test: hold SCL low externally while running a command
        apb_wr(A_TMO_CFG, 32'd2, 4'hF); // ~512 cycles
        force_scl_low = 1'b1;
        apb_wr(A_CMD_DATA, CMD_START | ({SLV_ADDR, 1'b0}), 4'hF);
        repeat (900) @(posedge clk);
        apb_rd(A_STATUS); check_eq(rdat[10], 1'b1, "TMO_ERR triggered");
        force_scl_low = 1'b0;
        wait_idle(20000);
        apb_wr(A_CMD_DATA, CMD_STOP, 4'hF);
        wait_idle(10000);
        apb_wr(A_STATUS, 32'h0700, 4'hF);
        apb_wr(A_TMO_CFG, 32'd0, 4'hF);

        // ---- T7: Internal loopback + FIFO OVR / FLUSH ----
        test_id = 7;
        apb_wr(A_CTRL, 32'h6, 4'hF);    // EN=0, AUTO_STOP=1, LOOP=1 (pre-load while EN=0)
        apb_wr(A_CMD_DATA, CMD_START | 32'hA0, 4'hF);
        apb_wr(A_CMD_DATA, CMD_STOP  | 32'h55, 4'hF);
        apb_rd(A_FIFO_LVL); check_eq(rdat[7:0], 8'd2, "TX preloaded while EN=0");
        apb_wr(A_CTRL, 32'h7, 4'hF);    // EN=1, LOOP=1
        wait_idle(20000);
        check_eq(m_scl_oe | m_sda_oe, 1'b0, "external pins idle during LOOP");
        apb_rd(A_STATUS); check_eq(rdat[9], 1'b1, "NACK in LOOP (no slave)");
        apb_wr(A_STATUS, 32'h0300, 4'hF);

        // TX OVR + FLUSH_TX while EN=0
        apb_wr(A_CTRL, 32'h2, 4'hF);    // EN=0
        repeat (9) apb_wr(A_CMD_DATA, 32'h11, 4'hF);
        apb_rd(A_STATUS);
        check_eq(rdat[3],  1'b1, "TX_FULL");
        check_eq(rdat[11], 1'b1, "TX_OVR");
        apb_wr(A_CTRL, 32'h12, 4'hF);   // FLUSH_TX
        repeat (12) @(posedge clk);
        apb_rd(A_STATUS); check_eq(rdat[2], 1'b1, "TX_EMPTY after FLUSH_TX");

        // ---- T8: Single-command 10-byte burst read (>8-entry RX FIFO, lossless pause) ----
        test_id = 8;
        apb_wr(A_STATUS, 32'h1F00, 4'hF);
        apb_wr(A_CTRL,   32'h3,    4'hF); // EN=1, AUTO_STOP=1
        apb_wr(A_CMD_DATA, CMD_START | ({SLV_ADDR, 1'b0}), 4'hF);
        apb_wr(A_CMD_DATA, 32'h30,                         4'hF);
        apb_wr(A_CMD_DATA, CMD_START | ({SLV_ADDR, 1'b1}), 4'hF);
        apb_wr(A_CMD_DATA, CMD_RD | CMD_STOP | 32'd9,      4'hF); // 10 bytes from 1 cmd!
        // Wait until RX FIFO fills to 8 entries (master automatically pauses SCL low)
        begin : wait_rx_full
            integer w;
            w = 0;
            apb_rd(A_STATUS);
            while (!rdat[5] && w < 20000) begin
                repeat (20) @(posedge clk);
                apb_rd(A_STATUS);
                w = w + 20;
            end
            check_eq(rdat[5], 1'b1, "RX_FULL reached during 10B burst");
        end
        // Drain all 10 bytes (last 2 resume immediately once space frees)
        begin : drain_10b
            integer b;
            for (b = 0; b < 10; b = b + 1) begin
                apb_rd(A_STATUS);
                while (rdat[4]) begin
                    repeat (10) @(posedge clk);
                    apb_rd(A_STATUS);
                end
                apb_rd(A_CMD_DATA);
                check_eq(rdat[7:0], (8'hA0 ^ (8'h30 + b[7:0])), "10B burst data");
            end
        end
        wait_idle(20000);
        apb_rd(A_STATUS);
        check_eq(rdat[12], 1'b0, "RX_OVR=0 (lossless stretch)");
        check_eq(rdat[8],  1'b1, "10B burst DONE");

        $display("----------------------------------------------");
        $display(" checks : %0d   errors : %0d", chk_cnt, err_cnt);
        if (err_cnt == 0) $display("TB RESULT: PASS - nexa_apb_i2c");
        else              $display("TB RESULT: FAIL - nexa_apb_i2c");
        $finish;
    end

endmodule
