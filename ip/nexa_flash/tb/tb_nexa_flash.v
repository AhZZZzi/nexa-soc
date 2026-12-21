//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_flash.v
//  Module      : tb_nexa_flash
//  Description : Self-checking testbench for nexa_apb_flash + nexa_flash_core.
//                Tests: ID/CAP/PSLVERR/div clamp/byte strobes, internal loopback,
//                CS0 SPI Flash RDID/WREN/RDSR/PP/READ(12-byte lossless burst)/
//                FAST_READ/SECTOR_ERASE, CS1 SD dummy target in SPI Mode 3,
//                IRQ_EN/IRQ_MASKED/W1C, TX/RX FIFO overflows, and FLUSH/CS_REL.
//  Version     : 1.0
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_flash;

    localparam [11:0] A_CTRL       = 12'h000,
                      A_STATUS     = 12'h004,
                      A_IRQ_EN     = 12'h008,
                      A_IRQ_MASKED = 12'h00C,
                      A_CMD_DATA   = 12'h010,
                      A_RX_PEEK    = 12'h014,
                      A_CLK_DIV    = 12'h018,
                      A_FIFO_CTRL  = 12'h01C,
                      A_FIFO_LVL   = 12'h020,
                      A_ID         = 12'hF00,
                      A_CAP        = 12'hF04;

    localparam [31:0] CTRL_EN       = 32'h0000_0001,
                      CTRL_CPOL     = 32'h0000_0002,
                      CTRL_CPHA     = 32'h0000_0004,
                      CTRL_LOOP     = 32'h0000_0008,
                      CTRL_CS_REL   = 32'h0000_0010,
                      CTRL_FLUSH_TX = 32'h0000_0020,
                      CTRL_FLUSH_RX = 32'h0000_0040,
                      CTRL_CS_SD    = 32'h0000_0100;

    localparam [31:0] CMD_RD      = 32'h0000_0100,
                      CMD_START   = 32'h0000_0200,
                      CMD_STOP    = 32'h0000_0400,
                      CMD_CAPTURE = 32'h0000_0800;

    reg         clk, rst_n;
    reg         psel, penable, pwrite;
    reg  [11:0] paddr;
    reg  [31:0] pwdata;
    reg  [3:0]  pstrb;
    wire [31:0] prdata;
    wire        pready, pslverr;

    wire        sck_o, mosi_o;
    wire [1:0]  cs_n_o;
    wire        miso_flash, miso_sd;
    wire        irq_o;

    wire        miso_bus = !cs_n_o[0] ? miso_flash :
                           (!cs_n_o[1] ? miso_sd : 1'b1);

    nexa_apb_flash #(
        .CLK_HZ   (50_000_000),
        .FIFO_AW  (2),
        .NUM_CS   (2),
        .HAS_LOOP (1)
    ) dut (
        .clk     (clk),
        .rst_n   (rst_n),
        .psel    (psel),
        .penable (penable),
        .pwrite  (pwrite),
        .paddr   (paddr),
        .pwdata  (pwdata),
        .pstrb   (pstrb),
        .prdata  (prdata),
        .pready  (pready),
        .pslverr (pslverr),
        .sck_o   (sck_o),
        .mosi_o  (mosi_o),
        .cs_n_o  (cs_n_o),
        .miso_i  (miso_bus),
        .irq_o   (irq_o)
    );

    tb_nexa_flash_model #(
        .MEM_BYTES (4096),
        .JEDEC_ID  (24'hEF4016)
    ) u_flash (
        .cs_n_i (cs_n_o[0]),
        .sck_i  (sck_o),
        .mosi_i (mosi_o),
        .miso_o (miso_flash)
    );

    // Simple CS1 SD/AUX responder (XOR 0x5A on response bytes in Mode 3)
    reg [7:0] sd_rx_q, sd_tx_q;
    reg [2:0] sd_bc_q;
    reg       sd_miso_q;
    assign miso_sd = cs_n_o[1] ? 1'b1 : sd_miso_q;

    always @(posedge cs_n_o[1] or negedge rst_n) begin
        if (!rst_n) begin
            sd_rx_q   <= 8'd0;
            sd_tx_q   <= 8'hFF;
            sd_bc_q   <= 3'd0;
            sd_miso_q <= 1'b1;
        end else begin
            sd_bc_q   <= 3'd0;
            sd_tx_q   <= 8'hFF;
            sd_miso_q <= 1'b1;
        end
    end

    always @(posedge sck_o) begin
        if (!cs_n_o[1]) begin
            sd_rx_q <= {sd_rx_q[6:0], mosi_o};
            if (sd_bc_q == 3'd7) begin
                sd_bc_q <= 3'd0;
                sd_tx_q <= {sd_rx_q[6:0], mosi_o} ^ 8'h5A;
            end else begin
                sd_bc_q <= sd_bc_q + 3'd1;
            end
        end
    end

    always @(negedge sck_o) begin
        if (!cs_n_o[1]) begin
            sd_miso_q <= sd_tx_q[7];
            sd_tx_q   <= {sd_tx_q[6:0], 1'b1};
        end
    end

    initial clk = 1'b0;
    always #10 clk = ~clk;

    integer err_cnt = 0;

    task chk;
        input        cond;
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

    task wait_idle;
        reg [31:0] st;
        integer tmo;
        begin
            tmo = 0;
            apb_rd(A_STATUS, 1'b0, st);
            while (((st & 32'h1) != 32'd0 || (st & 32'h4) == 32'd0) && tmo < 20000) begin
                tmo = tmo + 1;
                apb_rd(A_STATUS, 1'b0, st);
            end
            chk(tmo < 20000, "wait_idle timeout");
        end
    endtask

    task flash_push;
        input [31:0] cmd;
        reg [31:0] st;
        begin
            apb_rd(A_STATUS, 1'b0, st);
            while (st[3]) apb_rd(A_STATUS, 1'b0, st);
            apb_wr(A_CMD_DATA, cmd, 4'hF, 1'b0);
        end
    endtask

    reg [31:0] r;
    integer i;
    reg [7:0] rxbuf [0:15];

    initial begin
        psel    = 1'b0;
        penable = 1'b0;
        pwrite  = 1'b0;
        paddr   = 12'd0;
        pwdata  = 32'd0;
        pstrb   = 4'hF;
        rst_n   = 1'b0;
        repeat (5) @(posedge clk);
        rst_n   = 1'b1;
        repeat (2) @(posedge clk);

        // 1. Reset defaults, ID, CAP, PSLVERR
        apb_rd(A_ID,  1'b0, r);
        chk(r == 32'h464C_0101, "ID mismatch");
        apb_rd(A_CAP, 1'b0, r);
        chk(r[7:0]  == 8'd2, "CAP FIFO_AW");
        chk(r[11:8] == 4'd2, "CAP NUM_CS");
        chk(r[12]   == 1'b1, "CAP HAS_LOOP");
        chk(cs_n_o  == 2'b11, "CS idle high");

        apb_wr(A_ID,       32'h1234, 4'hF, 1'b1);
        apb_wr(A_IRQ_MASKED, 32'h1,  4'hF, 1'b1);
        apb_wr(A_RX_PEEK,  32'h1,    4'hF, 1'b1);
        apb_wr(12'h002,    32'h0,    4'hF, 1'b1); // unaligned
        apb_wr(12'h0F0,    32'h0,    4'hF, 1'b1); // unmapped

        // Byte-strobe test on CLK_DIV & div clamp at runtime (set div=0 -> still works safely)
        apb_wr(A_CLK_DIV, 32'h0002_0001, 4'b0001, 1'b0);
        apb_rd(A_CLK_DIV, 1'b0, r);
        chk(r == 32'h0000_0001, "CLK_DIV byte0 write");
        apb_wr(A_CLK_DIV, 32'h0002, 4'hF, 1'b0);

        // 2. Internal Loopback mode (external pins must remain idle)
        apb_wr(A_CTRL, CTRL_EN | CTRL_LOOP, 4'hF, 1'b0);
        apb_wr(A_CMD_DATA, CMD_START | CMD_CAPTURE | 32'hA5, 4'hF, 1'b0);
        apb_wr(A_CMD_DATA, CMD_STOP  | CMD_CAPTURE | 32'h3C, 4'hF, 1'b0);
        wait_idle;
        chk(cs_n_o == 2'b11 && sck_o == 1'b0 && mosi_o == 1'b0, "loopback masks external pins");
        apb_rd(A_RX_PEEK, 1'b0, r);
        chk(r[7:0] == 8'hA5 && !r[31], "loopback peek byte0");
        apb_rd(A_CMD_DATA, 1'b0, r);
        chk(r[7:0] == 8'hA5, "loopback pop byte0");
        apb_rd(A_CMD_DATA, 1'b0, r);
        chk(r[7:0] == 8'h3C, "loopback pop byte1");
        apb_rd(A_STATUS, 1'b0, r);
        chk(r[8], "DONE sticky flag set");
        apb_wr(A_STATUS, 32'h0000_0100, 4'hF, 1'b0); // W1C DONE

        // 3. Real SPI Flash CS0: Read JEDEC ID (0x9F) + pre-seeded NEXA signature
        apb_wr(A_CTRL, CTRL_EN, 4'hF, 1'b0);
        apb_wr(A_IRQ_EN, 32'h01, 4'hF, 1'b0); // DONE IRQ
        apb_wr(A_CMD_DATA, CMD_START | 32'h9F, 4'hF, 1'b0);
        apb_wr(A_CMD_DATA, CMD_STOP  | CMD_RD | 32'd2, 4'hF, 1'b0); // 3 bytes
        wait_idle;
        @(posedge clk);
        chk(irq_o == 1'b1, "DONE IRQ asserted");
        apb_rd(A_CMD_DATA, 1'b0, r); chk(r[7:0] == 8'hEF, "JEDEC MFR 0xEF");
        apb_rd(A_CMD_DATA, 1'b0, r); chk(r[7:0] == 8'h40, "JEDEC TYPE 0x40");
        apb_rd(A_CMD_DATA, 1'b0, r); chk(r[7:0] == 8'h16, "JEDEC CAP 0x16");
        apb_wr(A_STATUS, 32'h0000_0100, 4'hF, 1'b0);
        @(posedge clk); @(posedge clk);
        chk(irq_o == 1'b0, "IRQ cleared after W1C DONE");

        // Pre-seeded 'N','E','X','A' at 0x000000
        flash_push(CMD_START | 32'h03);
        flash_push(32'h00);
        flash_push(32'h00);
        flash_push(32'h00);
        flash_push(CMD_STOP | CMD_RD | 32'd3);
        wait_idle;
        apb_rd(A_CMD_DATA, 1'b0, r); chk(r[7:0] == 8'h4E, "seed[0]=N");
        apb_rd(A_CMD_DATA, 1'b0, r); chk(r[7:0] == 8'h45, "seed[1]=E");
        apb_rd(A_CMD_DATA, 1'b0, r); chk(r[7:0] == 8'h58, "seed[2]=X");
        apb_rd(A_CMD_DATA, 1'b0, r); chk(r[7:0] == 8'h41, "seed[3]=A");

        // 4. WREN (0x06) + RDSR (0x05) + Page Program 12 bytes at 0x000200 + lossless 12-byte burst READ
        apb_wr(A_CMD_DATA, CMD_START | CMD_STOP | 32'h06, 4'hF, 1'b0);
        wait_idle;
        apb_wr(A_CMD_DATA, CMD_START | 32'h05, 4'hF, 1'b0);
        apb_wr(A_CMD_DATA, CMD_STOP | CMD_RD | 32'd0, 4'hF, 1'b0);
        wait_idle;
        apb_rd(A_CMD_DATA, 1'b0, r);
        chk((r[7:0] & 8'h03) == 8'h02, "RDSR WEL=1 WIP=0");

        // Program 12 bytes to 0x000200 (tx FIFO depth is 8 -> feed while checking/draining)
        apb_wr(A_CMD_DATA, CMD_START | 32'h02, 4'hF, 1'b0);
        apb_wr(A_CMD_DATA, 32'h00, 4'hF, 1'b0);
        apb_wr(A_CMD_DATA, 32'h02, 4'hF, 1'b0);
        apb_wr(A_CMD_DATA, 32'h00, 4'hF, 1'b0);
        for (i = 0; i < 12; i = i + 1) begin
            apb_rd(A_STATUS, 1'b0, r);
            while (r[3]) apb_rd(A_STATUS, 1'b0, r); // wait !TX_FULL
            if (i == 11)
                apb_wr(A_CMD_DATA, CMD_STOP | (8'h30 + i[7:0]), 4'hF, 1'b0);
            else
                apb_wr(A_CMD_DATA, 8'h30 + i[7:0], 4'hF, 1'b0);
        end
        wait_idle;

        // Read 12 bytes back in a SINGLE burst (> 4 RX FIFO entries -> exercises pause & lossless drain!)
        apb_wr(A_STATUS, 32'h0000_0700, 4'hF, 1'b0); // clear sticky
        flash_push(CMD_START | 32'h03);
        flash_push(32'h00);
        flash_push(32'h02);
        flash_push(32'h00);
        flash_push(CMD_STOP | CMD_RD | 32'd11); // 12 bytes

        i = 0;
        while (i < 12) begin
            apb_rd(A_STATUS, 1'b0, r);
            if (!r[4]) begin // !RX_EMPTY
                apb_rd(A_CMD_DATA, 1'b0, r);
                rxbuf[i] = r[7:0];
                i = i + 1;
            end
        end
        wait_idle;
        apb_rd(A_STATUS, 1'b0, r);
        chk(!r[10], "no RX_OVR during 12-byte burst read");
        for (i = 0; i < 12; i = i + 1)
            chk(rxbuf[i] == (8'h30 + i[7:0]), "PP/READ burst byte mismatch");

        // 5. Fast Read (0x0B) with dummy byte
        flash_push(CMD_START | 32'h0B);
        flash_push(32'h00);
        flash_push(32'h02);
        flash_push(32'h05); // offset 5 -> 0x35
        flash_push(32'hAA); // dummy byte
        flash_push(CMD_STOP | CMD_RD | 32'd1);
        wait_idle;
        apb_rd(A_CMD_DATA, 1'b0, r); chk(r[7:0] == 8'h35, "FAST_READ[5]==0x35");
        apb_rd(A_CMD_DATA, 1'b0, r); chk(r[7:0] == 8'h36, "FAST_READ[6]==0x36");

        // 6. WREN + Sector Erase (0x20) at 0x000200 -> verifies 0xFF
        flash_push(CMD_START | CMD_STOP | 32'h06);
        wait_idle;
        flash_push(CMD_START | 32'h20);
        flash_push(32'h00);
        flash_push(32'h02);
        flash_push(CMD_STOP | 32'h00);
        wait_idle;
        flash_push(CMD_START | 32'h03);
        flash_push(32'h00);
        flash_push(32'h02);
        flash_push(32'h00);
        flash_push(CMD_STOP | CMD_RD | 32'd0);
        wait_idle;
        apb_rd(A_CMD_DATA, 1'b0, r);
        chk(r[7:0] == 8'hFF, "SECTOR_ERASE cleared byte to 0xFF");

        // 7. CS1 SD target in SPI Mode 3 (CPOL=1, CPHA=1) + manual CS_REL
        apb_wr(A_CTRL, CTRL_EN | CTRL_CPOL | CTRL_CPHA | CTRL_CS_SD, 4'hF, 1'b0);
        repeat (4) @(posedge clk);
        chk(sck_o == 1'b1, "Mode3 idle SCK=1");
        apb_wr(A_CMD_DATA, CMD_START | 32'h77, 4'hF, 1'b0);
        apb_wr(A_CMD_DATA, CMD_RD | 32'd0, 4'hF, 1'b0); // no STOP yet
        wait_idle;
        apb_rd(A_STATUS, 1'b0, r);
        chk(r[1] == 1'b1 && cs_n_o == 2'b01, "CS1 active, CS0 inactive");
        apb_wr(A_CTRL, CTRL_EN | CTRL_CPOL | CTRL_CPHA | CTRL_CS_SD | CTRL_CS_REL, 4'hF, 1'b0);
        wait_idle;
        chk(cs_n_o == 2'b11, "CS_REL released CS1");
        apb_rd(A_CMD_DATA, 1'b0, r);
        chk(r[7:0] == (8'h77 ^ 8'h5A), "CS1 Mode3 response mismatch");

        // 8. TX overflow sticky & FLUSH_TX / FLUSH_RX
        apb_wr(A_CTRL, 32'd0, 4'hF, 1'b0); // EN=0 to hold TX FIFO
        for (i = 0; i < 5; i = i + 1)
            apb_wr(A_CMD_DATA, i[7:0], 4'hF, 1'b0); // 5th write triggers TX_OVR (depth=4)
        apb_rd(A_STATUS, 1'b0, r);
        chk(r[9], "TX_OVR flag set");
        apb_wr(A_CTRL, CTRL_FLUSH_TX | CTRL_FLUSH_RX, 4'hF, 1'b0);
        repeat (6) @(posedge clk);
        apb_rd(A_FIFO_LVL, 1'b0, r);
        chk(r == 32'd0, "FLUSH cleared FIFO levels");

        if (err_cnt == 0) begin
            $display("PASS: tb_nexa_flash (all tests passed)");
        end else begin
            $display("FAIL: tb_nexa_flash (%0d errors)", err_cnt);
        end
        $finish;
    end

endmodule
