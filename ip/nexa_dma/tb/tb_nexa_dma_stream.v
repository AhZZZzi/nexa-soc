//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_dma_stream.v
//  Module      : tb_nexa_dma_stream
//  Description : Self-checking testbench for the stream mode of nexa_dma. The
//                DMA master writes into a real nexa_axi_sram. A stream source
//                (with random gaps) plays the camera.
//  Clock/Reset : clk 100 MHz, active-low reset
//  Version     : 1.0
//  Notes       : T1 full frame with tlast, T2 destination crossing a 4 KB
//                boundary (burst split), T3 early tlast (short frame),
//                T4 LEN reached without tlast (nothing more is consumed),
//                T5 error cases (LEN = 0 -> ERR, misaligned SRC allowed in
//                stream mode), T6 STREAM bit locked while BUSY, T7 memory mode
//                still works afterwards, T8 tready low while idle.
//                Last line printed: TB RESULT: PASS or TB RESULT: FAIL.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_dma_stream;

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    localparam [31:0] R_CTRL = 32'h00, R_STATUS = 32'h04, R_SRC = 32'h08,
                      R_DST  = 32'h0C, R_LEN    = 32'h10, R_INFO = 32'h14,
                      R_XFER = 32'h18;

    //--------------------------------------------------------------------------
    // wires
    //--------------------------------------------------------------------------
    wire [3:0]  m_awid, m_arid, m_bid, m_rid;
    wire [31:0] m_awaddr, m_araddr, m_wdata, m_rdata;
    wire [7:0]  m_awlen, m_arlen;
    wire [2:0]  m_awsize, m_arsize;
    wire [1:0]  m_awburst, m_arburst, m_bresp, m_rresp;
    wire [3:0]  m_wstrb;
    wire        m_awvalid, m_awready, m_wvalid, m_wready, m_wlast;
    wire        m_bvalid, m_bready, m_arvalid, m_arready, m_rvalid, m_rready, m_rlast;

    reg  [3:0]  c_awid = 0, c_arid = 0;
    reg  [31:0] c_awaddr = 0, c_araddr = 0, c_wdata = 0;
    reg  [3:0]  c_wstrb = 4'hF;
    reg         c_awvalid = 0, c_wvalid = 0, c_arvalid = 0;
    reg         c_bready = 1, c_rready = 1;
    wire        c_awready, c_wready, c_bvalid, c_arready, c_rvalid, c_rlast;
    wire [3:0]  c_bid, c_rid;
    wire [1:0]  c_bresp, c_rresp;
    wire [31:0] c_rdata;

    reg  [31:0] str_tdata = 0;
    reg         str_tvalid = 0, str_tlast = 0;
    wire        str_tready;
    wire        irq_o;

    nexa_dma #(.ID_W(4), .MAX_BEATS(16)) dut (
        .clk(clk), .rst_n(rst_n),
        .m_awid(m_awid), .m_awaddr(m_awaddr), .m_awlen(m_awlen), .m_awsize(m_awsize),
        .m_awburst(m_awburst), .m_awvalid(m_awvalid), .m_awready(m_awready),
        .m_wdata(m_wdata), .m_wstrb(m_wstrb), .m_wlast(m_wlast),
        .m_wvalid(m_wvalid), .m_wready(m_wready),
        .m_bid(m_bid), .m_bresp(m_bresp), .m_bvalid(m_bvalid), .m_bready(m_bready),
        .m_arid(m_arid), .m_araddr(m_araddr), .m_arlen(m_arlen), .m_arsize(m_arsize),
        .m_arburst(m_arburst), .m_arvalid(m_arvalid), .m_arready(m_arready),
        .m_rid(m_rid), .m_rdata(m_rdata), .m_rresp(m_rresp), .m_rlast(m_rlast),
        .m_rvalid(m_rvalid), .m_rready(m_rready),
        .c_awid(c_awid), .c_awaddr(c_awaddr), .c_awvalid(c_awvalid), .c_awready(c_awready),
        .c_wdata(c_wdata), .c_wstrb(c_wstrb), .c_wvalid(c_wvalid), .c_wready(c_wready),
        .c_bid(c_bid), .c_bresp(c_bresp), .c_bvalid(c_bvalid), .c_bready(c_bready),
        .c_arid(c_arid), .c_araddr(c_araddr), .c_arvalid(c_arvalid), .c_arready(c_arready),
        .c_rid(c_rid), .c_rdata(c_rdata), .c_rresp(c_rresp), .c_rlast(c_rlast),
        .c_rvalid(c_rvalid), .c_rready(c_rready),
        .str_tdata_i(str_tdata), .str_tvalid_i(str_tvalid),
        .str_tready_o(str_tready), .str_tlast_i(str_tlast),
        .irq_o(irq_o)
    );

    nexa_axi_sram #(.ID_W(4), .ADDR_BITS(12)) sram (      // 16 KB
        .clk(clk), .rst_n(rst_n),
        .s_awid(m_awid), .s_awaddr(m_awaddr), .s_awlen(m_awlen), .s_awsize(m_awsize),
        .s_awvalid(m_awvalid), .s_awready(m_awready),
        .s_wdata(m_wdata), .s_wstrb(m_wstrb), .s_wlast(m_wlast),
        .s_wvalid(m_wvalid), .s_wready(m_wready),
        .s_bid(m_bid), .s_bresp(m_bresp), .s_bvalid(m_bvalid), .s_bready(m_bready),
        .s_arid(m_arid), .s_araddr(m_araddr), .s_arlen(m_arlen), .s_arsize(m_arsize),
        .s_arvalid(m_arvalid), .s_arready(m_arready),
        .s_rid(m_rid), .s_rdata(m_rdata), .s_rresp(m_rresp), .s_rlast(m_rlast),
        .s_rvalid(m_rvalid), .s_rready(m_rready)
    );

    //--------------------------------------------------------------------------
    // memory back door (SRAM = four byte lanes)
    //--------------------------------------------------------------------------
    function [31:0] mem_rd;
        input integer widx;
        begin
            mem_rd = { sram.u_mem.g_ram.g_lane[3].lane[widx],
                       sram.u_mem.g_ram.g_lane[2].lane[widx],
                       sram.u_mem.g_ram.g_lane[1].lane[widx],
                       sram.u_mem.g_ram.g_lane[0].lane[widx] };
        end
    endfunction

    task mem_wr;
        input integer widx;
        input [31:0]  d;
        begin
            sram.u_mem.g_ram.g_lane[0].lane[widx] = d[7:0];
            sram.u_mem.g_ram.g_lane[1].lane[widx] = d[15:8];
            sram.u_mem.g_ram.g_lane[2].lane[widx] = d[23:16];
            sram.u_mem.g_ram.g_lane[3].lane[widx] = d[31:24];
        end
    endtask

    //--------------------------------------------------------------------------
    // checks
    //--------------------------------------------------------------------------
    integer errors = 0;
    integer checks = 0;

    task check;
        input [31:0]     got;
        input [31:0]     exp;
        input [8*28-1:0] tag;
        begin
            checks = checks + 1;
            if (got !== exp) begin
                errors = errors + 1;
                $display("[%0t] FAIL %0s: got 0x%08h expected 0x%08h", $time, tag, got, exp);
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // register master (AXI4 single beat)
    //--------------------------------------------------------------------------
    reg [31:0] rd_data;
    reg [1:0]  wr_resp, rd_resp;

    task cfg_wr;
        input [31:0] a;
        input [31:0] d;
        begin
            @(posedge clk); #1;
            c_awaddr = a; c_awvalid = 1'b1; c_wdata = d; c_wstrb = 4'hF; c_wvalid = 1'b1;
            @(posedge clk); #1;
            c_awvalid = 1'b0; c_wvalid = 1'b0;
            while (!c_bvalid) begin @(posedge clk); #1; end
            wr_resp = c_bresp;
            @(posedge clk); #1;
        end
    endtask

    task cfg_rd;
        input [31:0] a;
        begin
            @(posedge clk); #1;
            c_araddr = a; c_arvalid = 1'b1;
            @(posedge clk); #1;
            c_arvalid = 1'b0;
            while (!c_rvalid) begin @(posedge clk); #1; end
            rd_data = c_rdata; rd_resp = c_rresp;
            @(posedge clk); #1;
        end
    endtask

    task wait_done;
        integer n;
        begin
            n = 0;
            cfg_rd(R_STATUS);
            while (!(rd_data & 32'h2) && n < 2000) begin
                repeat (5) @(posedge clk);
                cfg_rd(R_STATUS);
                n = n + 1;
            end
            if (!(rd_data & 32'h2)) begin
                errors = errors + 1;
                $display("[%0t] FAIL: DMA never finished", $time);
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // stream source: n words, value = base + i, tlast on the last one when
    // with_last = 1, random gaps. consumed counts accepted words.
    //--------------------------------------------------------------------------
    integer consumed = 0;
    always @(posedge clk) if (str_tvalid && str_tready) consumed = consumed + 1;

    task send_stream;
        input integer n;
        input [31:0]  base;
        input         with_last;
        integer i;
        begin
            for (i = 0; i < n; i = i + 1) begin
                str_tvalid = 1'b0;
                while (($random & 3) == 0) begin @(posedge clk); #1; end   // random gap
                str_tdata  = base + i;
                str_tvalid = 1'b1;
                str_tlast  = with_last && (i == n - 1);
                @(posedge clk);                       // handshake edge when tready was 1
                while (!str_tready) @(posedge clk);   // (read at the edge = value before it)
                #1;
            end
            str_tvalid = 1'b0;
            str_tlast  = 1'b0;
        end
    endtask

    // check n words in memory starting at byte address a, value = base + i
    task check_mem;
        input [31:0]     a;
        input integer    n;
        input [31:0]     base;
        input [8*28-1:0] tag;
        integer i;
        begin
            for (i = 0; i < n; i = i + 1)
                check(mem_rd(a/4 + i), base + i, tag);
        end
    endtask

    task dma_stream_cfg;
        input [31:0] dst;
        input [31:0] len;
        begin
            cfg_wr(R_DST,  dst);
            cfg_wr(R_LEN,  len);
            cfg_wr(R_CTRL, 32'h4);                  // STREAM
        end
    endtask

    task dma_go;
        begin
            cfg_wr(R_CTRL, 32'h5);                  // STREAM | START
        end
    endtask

    //--------------------------------------------------------------------------
    // watchdog
    //--------------------------------------------------------------------------
    initial begin
        #5000000;
        $display("TB RESULT: FAIL (timeout)");
        $finish;
    end

    //--------------------------------------------------------------------------
    // sequence
    //--------------------------------------------------------------------------
    integer i;
    initial begin
        for (i = 0; i < 4096; i = i + 1) mem_wr(i, 32'hDEAD_0000 + i);   // known fill
        #50;
        rst_n = 1'b1;
        repeat (5) @(posedge clk);

        // ---- T8: tready stays low while idle -------------------------------
        check(str_tready, 32'd0, "T8 tready idle");

        // ---- T1: 64 words, tlast on the last ---------------------------------
        dma_stream_cfg(32'h0000_0400, 32'd256);
        dma_go;
        fork
            send_stream(64, 32'hA000_0000, 1'b1);
            wait_done;
        join
        cfg_rd(R_STATUS); check(rd_data, 32'h2, "T1 STATUS done only");
        cfg_rd(R_XFER);   check(rd_data, 32'd256, "T1 XFER");
        check_mem(32'h400, 64, 32'hA000_0000, "T1 mem");
        check(mem_rd((32'h400/4) + 64), 32'hDEAD_0000 + (32'h400/4) + 64, "T1 word after frame");
        cfg_wr(R_STATUS, 32'h6);

        // ---- T2: destination crosses a 4 KB boundary (0xFE0 .. 0x105F) ------
        // SRAM is 16 KB, so the second page is at 0x1000.
        dma_stream_cfg(32'h0000_0FE0, 32'd128);
        dma_go;
        fork
            send_stream(32, 32'hB000_0000, 1'b1);
            wait_done;
        join
        cfg_rd(R_XFER);   check(rd_data, 32'd128, "T2 XFER");
        check_mem(32'h0FE0, 32, 32'hB000_0000, "T2 mem");
        cfg_wr(R_STATUS, 32'h6);

        // ---- T3: early tlast: LEN 256 but only 10 words --------------------------
        dma_stream_cfg(32'h0000_0800, 32'd256);
        dma_go;
        fork
            send_stream(10, 32'hC000_0000, 1'b1);
            wait_done;
        join
        cfg_rd(R_STATUS); check(rd_data, 32'h2, "T3 STATUS");
        cfg_rd(R_XFER);   check(rd_data, 32'd40, "T3 XFER");
        check_mem(32'h800, 10, 32'hC000_0000, "T3 mem");
        check(mem_rd((32'h800/4) + 10), 32'hDEAD_0000 + (32'h800/4) + 10, "T3 word after short frame");
        cfg_wr(R_STATUS, 32'h6);

        // ---- T4: LEN reached without tlast: DMA stops after exactly 16 words ------
        consumed = 0;
        dma_stream_cfg(32'h0000_0C00, 32'd64);
        dma_go;
        fork
            send_stream(16, 32'hD000_0000, 1'b0);   // LEN worth of data, no tlast
            wait_done;
        join
        cfg_rd(R_XFER);   check(rd_data, 32'd64, "T4 XFER");
        check_mem(32'hC00, 16, 32'hD000_0000, "T4 mem");
        check(consumed, 32'd16, "T4 words consumed");
        check(str_tready, 32'd0, "T4 tready low after done");
        check(mem_rd((32'hC00/4) + 16), 32'hDEAD_0000 + (32'hC00/4) + 16, "T4 word after LEN");
        cfg_wr(R_STATUS, 32'h6);

        // ---- T5: errors ----------------------------------------------------------
        cfg_wr(R_LEN, 32'd0);                       // STREAM still set, LEN = 0
        cfg_wr(R_CTRL, 32'h5);
        cfg_rd(R_STATUS); check(rd_data, 32'h6, "T5 LEN=0 -> DONE+ERR");
        cfg_wr(R_STATUS, 32'h6);
        cfg_wr(R_SRC, 32'h0000_0003);               // misaligned SRC is ignored in stream mode
        dma_stream_cfg(32'h0000_1000, 32'd16);
        dma_go;
        fork
            send_stream(4, 32'hE000_0000, 1'b1);
            wait_done;
        join
        cfg_rd(R_STATUS); check(rd_data, 32'h2, "T5 misaligned SRC ok in stream");
        check_mem(32'h1000, 4, 32'hE000_0000, "T5 mem");
        cfg_wr(R_STATUS, 32'h6);

        // ---- T6: STREAM bit is locked while BUSY -----------------------------------
        dma_stream_cfg(32'h0000_1400, 32'd32);
        dma_go;
        cfg_wr(R_CTRL, 32'h0);                      // try to clear STREAM while busy
        cfg_rd(R_CTRL);   check(rd_data & 32'h4, 32'h4, "T6 STREAM locked");
        fork
            send_stream(8, 32'hF000_0000, 1'b1);
            wait_done;
        join
        check_mem(32'h1400, 8, 32'hF000_0000, "T6 mem");
        cfg_wr(R_STATUS, 32'h6);

        // ---- T7: memory mode still works after streaming ------------------------------
        cfg_wr(R_CTRL, 32'h0);                      // STREAM off
        for (i = 0; i < 16; i = i + 1) mem_wr((32'h2000/4) + i, 32'h5500_0000 + i);
        cfg_wr(R_SRC, 32'h0000_2000);
        cfg_wr(R_DST, 32'h0000_2400);
        cfg_wr(R_LEN, 32'd64);
        cfg_wr(R_CTRL, 32'h1);                      // START, memory source
        wait_done;
        cfg_rd(R_STATUS); check(rd_data, 32'h2, "T7 STATUS");
        check_mem(32'h2400, 16, 32'h5500_0000, "T7 mem copy");
        cfg_wr(R_STATUS, 32'h6);

        $display("----------------------------------------------");
        $display(" checks : %0d   errors : %0d", checks, errors);
        if (errors == 0) $display("TB RESULT: PASS - nexa_dma stream mode");
        else             $display("TB RESULT: FAIL - nexa_dma stream mode");
        $finish;
    end

endmodule
