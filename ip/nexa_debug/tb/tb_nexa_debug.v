`timescale 1ns/1ps

module tb_nexa_debug;

    reg clk = 1'b0;
    always #5 clk = ~clk;

    localparam integer DIV = 15; // 16 clocks per bit for fast simulation

    reg         rst_n = 1'b0;
    reg         rxd = 1'b1;
    wire        txd;

    wire [3:0]  m_awid, m_arid;
    wire [31:0] m_awaddr, m_wdata, m_araddr;
    wire [7:0]  m_awlen, m_arlen;
    wire [2:0]  m_awsize, m_arsize;
    wire [1:0]  m_awburst, m_arburst;
    wire        m_awvalid, m_wlast, m_wvalid, m_bready, m_arvalid, m_rready;
    wire [3:0]  m_wstrb;
    reg         m_awready = 1'b0, m_wready = 1'b0, m_bvalid = 1'b0;
    reg  [3:0]  m_bid = 4'd0, m_rid = 4'd0;
    reg  [1:0]  m_bresp = 2'd0, m_rresp = 2'd0;
    reg         m_arready = 1'b0, m_rlast = 1'b0, m_rvalid = 1'b0;
    reg  [31:0] m_rdata = 32'd0;

    reg         cpu_trapped = 1'b0, bus_err_i = 1'b0;
    wire        cpu_halt_req, sys_rst_req, busy;

    nexa_debug #(
        .ID_W(4), .ADDR_W(32), .DATA_W(32),
        .CLK_HZ(100_000_000), .BAUD_HZ(115_200), .BIT_DIV_RST(DIV),
        .HAS_BURST(1), .MAX_BURST(64), .HAS_CPU_CTRL(1)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .rxd_i(rxd), .txd_o(txd),
        .m_awid(m_awid), .m_awaddr(m_awaddr), .m_awlen(m_awlen),
        .m_awsize(m_awsize), .m_awburst(m_awburst), .m_awvalid(m_awvalid), .m_awready(m_awready),
        .m_wdata(m_wdata), .m_wstrb(m_wstrb), .m_wlast(m_wlast), .m_wvalid(m_wvalid), .m_wready(m_wready),
        .m_bid(m_bid), .m_bresp(m_bresp), .m_bvalid(m_bvalid), .m_bready(m_bready),
        .m_arid(m_arid), .m_araddr(m_araddr), .m_arlen(m_arlen),
        .m_arsize(m_arsize), .m_arburst(m_arburst), .m_arvalid(m_arvalid), .m_arready(m_arready),
        .m_rid(m_rid), .m_rdata(m_rdata), .m_rresp(m_rresp),
        .m_rlast(m_rlast), .m_rvalid(m_rvalid), .m_rready(m_rready),
        .cpu_trapped_i(cpu_trapped), .bus_err_i(bus_err_i),
        .cpu_halt_req_o(cpu_halt_req), .sys_rst_req_o(sys_rst_req), .busy_o(busy)
    );

    // Compact instance (HAS_BURST=0, HAS_CPU_CTRL=0)
    reg         c_rxd = 1'b1;
    wire        c_txd;
    wire [3:0]  c_awid, c_arid, c_wstrb;
    wire [31:0] c_awaddr, c_wdata, c_araddr;
    wire [7:0]  c_awlen, c_arlen;
    wire [2:0]  c_awsize, c_arsize;
    wire [1:0]  c_awburst, c_arburst;
    wire        c_awvalid, c_wlast, c_wvalid, c_bready, c_arvalid, c_rready;
    wire        c_cpu_halt, c_sys_rst, c_busy;

    nexa_debug #(
        .BIT_DIV_RST(DIV), .HAS_BURST(0), .HAS_CPU_CTRL(0), .HAS_COUNTERS(0)
    ) dut2 (
        .clk(clk), .rst_n(rst_n),
        .rxd_i(c_rxd), .txd_o(c_txd),
        .m_awid(c_awid), .m_awaddr(c_awaddr), .m_awlen(c_awlen),
        .m_awsize(c_awsize), .m_awburst(c_awburst), .m_awvalid(c_awvalid), .m_awready(1'b1),
        .m_wdata(c_wdata), .m_wstrb(c_wstrb), .m_wlast(c_wlast), .m_wvalid(c_wvalid), .m_wready(1'b1),
        .m_bid(4'd0), .m_bresp(2'd0), .m_bvalid(1'b0), .m_bready(c_bready),
        .m_arid(c_arid), .m_araddr(c_araddr), .m_arlen(c_arlen),
        .m_arsize(c_arsize), .m_arburst(c_arburst), .m_arvalid(c_arvalid), .m_arready(1'b1),
        .m_rid(4'd0), .m_rdata(32'd0), .m_rresp(2'd0), .m_rlast(1'b1), .m_rvalid(1'b0), .m_rready(c_rready),
        .cpu_trapped_i(1'b0), .bus_err_i(1'b0),
        .cpu_halt_req_o(c_cpu_halt), .sys_rst_req_o(c_sys_rst), .busy_o(c_busy)
    );

    // ------------------------------------------------------------------
    // Behavioral AXI4 SRAM + Error region slave model (256 words @ 0x1000_0000..0x1000_1FFC)
    // Addresses with bit [28]==0 & bit [29]==1 (0x2000_xxxx) OK, 0xDEAD_xxxx -> SLVERR
    // Also tracks 4 KB burst crossing errors.
    // ------------------------------------------------------------------
    reg [31:0] mem [0:2047];
    reg        wr_aw_got = 1'b0, wr_w_got = 1'b0;
    reg [31:0] wr_addr_lat = 32'd0, wr_data_lat = 32'd0;
    reg [3:0]  wr_strb_lat = 4'd0;
    reg        rd_active = 1'b0;
    reg [31:0] rd_addr_lat = 32'd0;
    reg [7:0]  rd_rem = 8'd0;
    integer    ar_burst_cnt = 0;
    integer    max_ar_len_seen = 0;
    reg        sys_rst_seen = 1'b0;
    always @(posedge clk) if (sys_rst_req) sys_rst_seen <= 1'b1;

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

    always @(posedge clk) begin
        if (!rst_n) begin
            m_awready <= 1'b1; m_wready <= 1'b1; m_bvalid <= 1'b0;
            m_arready <= 1'b1; m_rvalid <= 1'b0; m_rlast <= 1'b0;
            wr_aw_got <= 1'b0; wr_w_got <= 1'b0; rd_active <= 1'b0;
        end else begin
            // Write channel
            if (m_bvalid && m_bready) m_bvalid <= 1'b0;
            if (m_awvalid && m_awready) begin
                wr_aw_got   <= 1'b1;
                wr_addr_lat <= m_awaddr;
            end
            if (m_wvalid && m_wready) begin
                wr_w_got    <= 1'b1;
                wr_data_lat <= m_wdata;
                wr_strb_lat <= m_wstrb;
            end
            if (((wr_aw_got || (m_awvalid && m_awready)) &&
                 (wr_w_got  || (m_wvalid  && m_wready))) && !m_bvalid) begin
                wr_aw_got <= 1'b0;
                wr_w_got  <= 1'b0;
                m_bvalid  <= 1'b1;
                if (((m_awvalid && m_awready) ? m_awaddr[31:16] : wr_addr_lat[31:16]) == 16'hDEAD) begin
                    m_bresp <= 2'b10; // SLVERR
                end else begin
                    m_bresp <= 2'b00;
                    begin : blk_wr
                        reg [31:0] wa, wd;
                        reg [3:0]  ws;
                        reg [10:0] idx;
                        wa = (m_awvalid && m_awready) ? m_awaddr : wr_addr_lat;
                        wd = (m_wvalid  && m_wready)  ? m_wdata  : wr_data_lat;
                        ws = (m_wvalid  && m_wready)  ? m_wstrb  : wr_strb_lat;
                        idx = wa[12:2];
                        if (ws[0]) mem[idx][7:0]   <= wd[7:0];
                        if (ws[1]) mem[idx][15:8]  <= wd[15:8];
                        if (ws[2]) mem[idx][23:16] <= wd[23:16];
                        if (ws[3]) mem[idx][31:24] <= wd[31:24];
                    end
                end
            end

            // Read channel (burst aware + checks 4 KB crossing!)
            if (m_arvalid && m_arready) begin
                m_arready   <= 1'b0;
                rd_active   <= 1'b1;
                rd_addr_lat <= m_araddr;
                rd_rem      <= m_arlen;
                ar_burst_cnt = ar_burst_cnt + 1;
                if (m_arlen > max_ar_len_seen) max_ar_len_seen = m_arlen;
                if (({20'd0, m_araddr[11:0]} + ({24'd0, m_arlen} * 32'd4)) >= 32'd4096) begin
                    $display("[%0t] FAIL: AXI AR burst crossed 4KB boundary addr=%08x len=%0d", $time, m_araddr, m_arlen);
                    errors = errors + 1;
                end
                m_rvalid <= 1'b1;
                m_rlast  <= (m_arlen == 8'd0);
                if (m_araddr[31:16] == 16'hDEAD) begin
                    m_rresp <= 2'b10;
                    m_rdata <= 32'hBAD0_DEAD;
                end else begin
                    m_rresp <= 2'b00;
                    m_rdata <= mem[m_araddr[12:2]];
                end
            end else if (rd_active && m_rvalid && m_rready) begin
                if (rd_rem == 8'd0) begin
                    rd_active <= 1'b0;
                    m_rvalid  <= 1'b0;
                    m_rlast   <= 1'b0;
                    m_arready <= 1'b1;
                end else begin
                    rd_rem      <= rd_rem - 8'd1;
                    rd_addr_lat <= rd_addr_lat + 32'd4;
                    m_rlast     <= (rd_rem == 8'd1);
                    if (rd_addr_lat[31:16] == 16'hDEAD) begin
                        m_rresp <= 2'b10;
                        m_rdata <= 32'hBAD0_DEAD;
                    end else begin
                        m_rresp <= 2'b00;
                        m_rdata <= mem[rd_addr_lat[12:2] + 11'd1];
                    end
                end
            end
        end
    end

    // ------------------------------------------------------------------
    // UART bit-banging host tasks (configurable bit clocks)
    // ------------------------------------------------------------------
    integer cur_bit_clks = (DIV + 1);

    task uart_send_byte;
        input [7:0] b;
        integer k;
        begin
            rxd = 1'b0;
            repeat (cur_bit_clks) @(posedge clk);
            for (k = 0; k < 8; k = k + 1) begin
                rxd = b[k];
                repeat (cur_bit_clks) @(posedge clk);
            end
            rxd = 1'b1;
            repeat (cur_bit_clks) @(posedge clk);
        end
    endtask

    task c_uart_send_byte;
        input [7:0] b;
        integer k;
        begin
            c_rxd = 1'b0;
            repeat (DIV + 1) @(posedge clk);
            for (k = 0; k < 8; k = k + 1) begin
                c_rxd = b[k];
                repeat (DIV + 1) @(posedge clk);
            end
            c_rxd = 1'b1;
            repeat (DIV + 1) @(posedge clk);
        end
    endtask

    task uart_recv_byte;
        output [7:0] b;
        input        use_c;
        integer t, k;
        reg [7:0] tmp;
        begin
            t = 0;
            while ((use_c ? c_txd : txd) !== 1'b0 && t < 5000) begin
                @(posedge clk);
                t = t + 1;
            end
            check(t < 5000, "UART TX start bit timeout");
            repeat (cur_bit_clks / 2) @(posedge clk);
            check((use_c ? c_txd : txd) === 1'b0, "UART TX start bit sample");
            for (k = 0; k < 8; k = k + 1) begin
                repeat (cur_bit_clks) @(posedge clk);
                tmp[k] = use_c ? c_txd : txd;
            end
            repeat (cur_bit_clks) @(posedge clk);
            check((use_c ? c_txd : txd) === 1'b1, "UART TX stop bit");
            b = tmp;
        end
    endtask

    task send_u32;
        input [31:0] v;
        begin
            uart_send_byte(v[7:0]);
            uart_send_byte(v[15:8]);
            uart_send_byte(v[23:16]);
            uart_send_byte(v[31:24]);
        end
    endtask

    task recv_u32;
        output [31:0] v;
        reg [7:0] b0, b1, b2, b3;
        begin
            uart_recv_byte(b0, 1'b0);
            uart_recv_byte(b1, 1'b0);
            uart_recv_byte(b2, 1'b0);
            uart_recv_byte(b3, 1'b0);
            v = {b3, b2, b1, b0};
        end
    endtask

    integer i;
    reg [7:0]  rx0, rx1, rx2, rx3, rx4, rx5, rx6, rx7;
    reg [31:0] rd32;
    reg [15:0] exp_val;

    initial begin
        for (i = 0; i < 2048; i = i + 1) mem[i] = 32'd0;
        repeat (6) @(posedge clk);
        rst_n = 1'b1;
        repeat (6) @(posedge clk);

        // ------------------------------------------------------------------
        // T1: Noise immunity before SOF & OP_PING
        // ------------------------------------------------------------------
        $display("T1: Noise before SOF & OP_PING");
        uart_send_byte(8'h12);
        uart_send_byte(8'hA5);
        check(!busy, "Noise without SOF=0x55 stays idle");
        uart_send_byte(8'h55);
        uart_send_byte(8'h01); // OP_PING
        uart_recv_byte(rx0, 1'b0); check_eq(rx0, 8'hAA, "PING ACK");
        uart_recv_byte(rx1, 1'b0); check_eq(rx1, 8'h00, "PING status");
        uart_recv_byte(rx2, 1'b0); check_eq(rx2, 8'h01, "PING VER");
        uart_recv_byte(rx3, 1'b0); check_eq(rx3, 8'h07, "PING CAPS");
        uart_recv_byte(rx4, 1'b0); check_eq(rx4, 8'h4E, "PING 'N'");
        uart_recv_byte(rx5, 1'b0); check_eq(rx5, 8'h44, "PING 'D'");
        uart_recv_byte(rx6, 1'b0); check_eq(rx6, 8'h42, "PING 'B'");
        uart_recv_byte(rx7, 1'b0); check_eq(rx7, 8'h47, "PING 'G'");

        // ------------------------------------------------------------------
        // T2: OP_WR32 (full + byte strobe) & OP_RD32
        // ------------------------------------------------------------------
        $display("T2: OP_WR32 (with byte strobes) & OP_RD32");
        uart_send_byte(8'h55); uart_send_byte(8'h03); uart_send_byte(8'h0F);
        send_u32(32'h1000_0020); send_u32(32'hCAFE_BABE);
        uart_recv_byte(rx0, 1'b0); check_eq(rx0, 8'hAA, "WR32 ACK");
        uart_recv_byte(rx1, 1'b0); check_eq(rx1, 8'h00, "WR32 OKAY");

        // Partial byte strobe write to byte 1 only (0010)
        uart_send_byte(8'h55); uart_send_byte(8'h03); uart_send_byte(8'h02);
        send_u32(32'h1000_0020); send_u32(32'h1234_5678);
        uart_recv_byte(rx0, 1'b0); check_eq(rx0, 8'hAA, "WR32 strb ACK");
        uart_recv_byte(rx1, 1'b0); check_eq(rx1, 8'h00, "WR32 strb OKAY");

        uart_send_byte(8'h55); uart_send_byte(8'h02);
        send_u32(32'h1000_0020);
        uart_recv_byte(rx0, 1'b0); check_eq(rx0, 8'hAA, "RD32 ACK");
        uart_recv_byte(rx1, 1'b0); check_eq(rx1, 8'h00, "RD32 OKAY");
        recv_u32(rd32); check_eq(rd32, 32'hCAFE_56BE, "RD32 matches byte-strobed word");

        // ------------------------------------------------------------------
        // T3: OP_WRBLK & OP_RDBLK across 4 KB boundary (0x1000_0FE8 -> 10 words)
        // ------------------------------------------------------------------
        $display("T3: OP_WRBLK & OP_RDBLK across 4KB boundary");
        uart_send_byte(8'h55); uart_send_byte(8'h05); uart_send_byte(8'd9); // 10 words
        send_u32(32'h1000_0FE8);
        for (i = 0; i < 10; i = i + 1)
            send_u32(32'hA500_0000 + i);
        uart_recv_byte(rx0, 1'b0); check_eq(rx0, 8'hAA, "WRBLK ACK");
        uart_recv_byte(rx1, 1'b0); check_eq(rx1, 8'h00, "WRBLK OKAY");

        ar_burst_cnt = 0; max_ar_len_seen = 0;
        uart_send_byte(8'h55); uart_send_byte(8'h04); uart_send_byte(8'd9); // 10 words
        send_u32(32'h1000_0FE8);
        uart_recv_byte(rx0, 1'b0); check_eq(rx0, 8'hAA, "RDBLK ACK");
        uart_recv_byte(rx1, 1'b0); check_eq(rx1, 8'd9,   "RDBLK LEN_USED=9");
        for (i = 0; i < 10; i = i + 1) begin
            recv_u32(rd32);
            check_eq(rd32, 32'hA500_0000 + i, "RDBLK word data");
        end
        uart_recv_byte(rx2, 1'b0); check_eq(rx2, 8'h00, "RDBLK RESP_OR=0");
        check(ar_burst_cnt >= 2 && max_ar_len_seen > 0, "RDBLK split cleanly at 4KB using multi-beat burst");

        // ------------------------------------------------------------------
        // T4: OP_CPU_CTL, OP_STATUS, SLVERR, and unknown opcode
        // ------------------------------------------------------------------
        $display("T4: OP_CPU_CTL, AXI SLVERR, OP_STATUS, unknown OP");
        cpu_trapped = 1'b1;
        sys_rst_seen = 1'b0;
        uart_send_byte(8'h55); uart_send_byte(8'h06); uart_send_byte(8'h03); // halt=1 | sys_rst=1
        uart_recv_byte(rx0, 1'b0); check_eq(rx0, 8'hAA, "CPU_CTL ACK");
        uart_recv_byte(rx1, 1'b0);
        check(cpu_halt_req === 1'b1, "cpu_halt_req asserted");
        check(sys_rst_seen === 1'b1, "sys_rst_req pulsed");
        check((rx1 & 8'h06) == 8'h06, "STATUS reports halt + trapped");
        repeat (12) @(posedge clk);
        check(sys_rst_req === 1'b0, "sys_rst_req auto-deasserted");

        // AXI SLVERR check
        uart_send_byte(8'h55); uart_send_byte(8'h02); send_u32(32'hDEAD_0004);
        uart_recv_byte(rx0, 1'b0); check_eq(rx0, 8'hAA, "RD32 SLVERR ACK");
        uart_recv_byte(rx1, 1'b0); check_eq(rx1, 8'h02, "RD32 RESP=SLVERR(2)");
        recv_u32(rd32);

        // OP_STATUS check (axi_err=1, rd_cnt > 0, wr_cnt > 0)
        uart_send_byte(8'h55); uart_send_byte(8'h08);
        uart_recv_byte(rx0, 1'b0); check_eq(rx0, 8'hAA, "STATUS ACK");
        uart_recv_byte(rx1, 1'b0); check(rx1[7] === 1'b1, "STATUS axi_err sticky set");
        uart_recv_byte(rx2, 1'b0); uart_recv_byte(rx3, 1'b0); // rd_cnt
        uart_recv_byte(rx4, 1'b0); uart_recv_byte(rx5, 1'b0); // wr_cnt
        exp_val = {rx3, rx2};
        check(exp_val >= 16'd12, "RD_CNT >= 12");

        // Unknown OP
        uart_send_byte(8'h55); uart_send_byte(8'h99);
        uart_recv_byte(rx0, 1'b0); check_eq(rx0, 8'hEE, "Unknown OP ERR header");
        uart_recv_byte(rx1, 1'b0); check_eq(rx1, 8'h99, "Unknown OP echoed");

        // Clear halt & sticky errs via CPU_CTL
        cpu_trapped = 1'b0;
        uart_send_byte(8'h55); uart_send_byte(8'h06); uart_send_byte(8'h04); // halt=0, clr_err=1
        uart_recv_byte(rx0, 1'b0); check_eq(rx0, 8'hAA, "CPU_CTL clr ACK");
        uart_recv_byte(rx1, 1'b0); check_eq(rx1, 8'h00, "CPU_CTL halt=0 & errs cleared");

        // ------------------------------------------------------------------
        // T5: OP_CFG_BAUD runtime switch (DIV=15 -> DIV=23) + PING at new baud
        // ------------------------------------------------------------------
        $display("T5: OP_CFG_BAUD dynamic switch");
        uart_send_byte(8'h55); uart_send_byte(8'h07);
        uart_send_byte(8'd23); uart_send_byte(8'd0);
        uart_recv_byte(rx0, 1'b0); check_eq(rx0, 8'hAA, "CFG_BAUD ACK at old baud");
        uart_recv_byte(rx1, 1'b0); check_eq(rx1, 8'h00, "CFG_BAUD status at old baud");
        repeat (5) @(posedge clk);
        cur_bit_clks = 24;
        uart_send_byte(8'h55); uart_send_byte(8'h01); // PING at new baud
        uart_recv_byte(rx0, 1'b0); check_eq(rx0, 8'hAA, "PING ACK at new baud");
        uart_recv_byte(rx1, 1'b0); uart_recv_byte(rx2, 1'b0); uart_recv_byte(rx3, 1'b0);
        uart_recv_byte(rx4, 1'b0); uart_recv_byte(rx5, 1'b0); uart_recv_byte(rx6, 1'b0); uart_recv_byte(rx7, 1'b0);

        // ------------------------------------------------------------------
        // T6: Compact dut2 (HAS_BURST=0, HAS_CPU_CTRL=0) rejects burst/cpu_ctl
        // ------------------------------------------------------------------
        $display("T6: Compact dut2 (HAS_BURST=0, HAS_CPU_CTRL=0)");
        cur_bit_clks = DIV + 1;
        c_uart_send_byte(8'h55); c_uart_send_byte(8'h01);
        uart_recv_byte(rx0, 1'b1); check_eq(rx0, 8'hAA, "dut2 PING ACK");
        uart_recv_byte(rx1, 1'b1); uart_recv_byte(rx2, 1'b1);
        uart_recv_byte(rx3, 1'b1); check_eq(rx3, 8'h00, "dut2 CAPS == 0");
        uart_recv_byte(rx4, 1'b1); uart_recv_byte(rx5, 1'b1); uart_recv_byte(rx6, 1'b1); uart_recv_byte(rx7, 1'b1);

        c_uart_send_byte(8'h55); c_uart_send_byte(8'h04); // RDBLK unsupported
        uart_recv_byte(rx0, 1'b1); check_eq(rx0, 8'hEE, "dut2 rejects RDBLK");
        uart_recv_byte(rx1, 1'b1); check_eq(rx1, 8'h04, "dut2 echoes OP_RDBLK");

        repeat (20) @(posedge clk);
        if (errors == 0) $display("TB RESULT: PASS");
        else             $display("TB RESULT: FAIL (%0d errors)", errors);
        $finish;
    end

endmodule
