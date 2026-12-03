//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_npu_ref.v
//  Module      : tb_nexa_npu_ref
//  Description : Runs the whole proposed network on nexa_npu_top, layer by
//                layer, and compares the final memory image byte by byte with
//                the one produced by nexa_ai_model/npu/gen_vectors.py.
//  Clock/Reset : 100 MHz clock, active-low reset
//  Version     : 1.0
//  Notes       : - Run from ip/nexa_npu/sim (vector paths are relative).
//                - Generate the vectors first: python npu/gen_vectors.py
//------------------------------------------------------------------------------
`timescale 1ns/1ps
`define VEC "../../../nexa_ai_model/npu/vectors/"

module tb_nexa_npu_ref;

    localparam LANES   = 8;
    localparam FIFO_AW = 3;
    localparam WORDS   = 32768;                         // 128 KB

    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    integer rseed = 1;

    reg  [3:0]  c_awid = 0, c_arid = 0;
    reg  [31:0] c_awaddr = 0, c_araddr = 0, c_wdata = 0;
    reg  [3:0]  c_wstrb = 4'hF;
    reg         c_awvalid = 0, c_wvalid = 0, c_arvalid = 0;
    reg         c_bready = 1, c_rready = 1;
    wire        c_awready, c_wready, c_bvalid, c_arready, c_rvalid, c_rlast;
    wire [3:0]  c_bid, c_rid;
    wire [1:0]  c_bresp, c_rresp;
    wire [31:0] c_rdata;
    wire        irq;

    wire [3:0]  m_awid, m_arid, m_bid, m_rid;
    wire [31:0] m_awaddr, m_araddr, m_wdata, m_rdata;
    wire [7:0]  m_awlen, m_arlen;
    wire [2:0]  m_awsize, m_arsize;
    wire [1:0]  m_awburst, m_arburst, m_bresp, m_rresp;
    wire [3:0]  m_wstrb;
    wire        m_awvalid, m_awready, m_wvalid, m_wready, m_wlast;
    wire        m_bvalid, m_bready, m_arvalid, m_arready, m_rvalid, m_rready, m_rlast;

    // memory side of the stall gates
    wire        s_awvalid, s_awready, s_wvalid, s_wready, s_bvalid, s_bready;
    wire        s_arvalid, s_arready, s_rvalid, s_rready;

    integer stall_pct = 0;
    reg [31:0] rnd = 0;
    reg g_aw = 1, g_w = 1, g_b = 1, g_ar = 1, g_r = 1;
    always @(posedge clk) begin
        rnd  <= $random(rseed);
        g_aw <= ((rnd[7:0]   % 100) >= stall_pct);
        g_w  <= ((rnd[15:8]  % 100) >= stall_pct);
        g_b  <= ((rnd[23:16] % 100) >= stall_pct);
        g_ar <= ((rnd[31:24] % 100) >= stall_pct);
        g_r  <= (((rnd[11:4] ^ rnd[27:20]) % 100) >= stall_pct);
    end

    assign s_awvalid = m_awvalid & g_aw;   assign m_awready = s_awready & g_aw;
    assign s_wvalid  = m_wvalid  & g_w;    assign m_wready  = s_wready  & g_w;
    assign m_bvalid  = s_bvalid  & g_b;    assign s_bready  = m_bready  & g_b;
    assign s_arvalid = m_arvalid & g_ar;   assign m_arready = s_arready & g_ar;
    assign m_rvalid  = s_rvalid  & g_r;    assign s_rready  = m_rready  & g_r;

    nexa_npu_top #(.ID_W(4), .LANES(LANES), .LANES_LOG2($clog2(LANES)),
                   .IBUF_AW(14), .WBUF_AW(11), .BBUF_AW(3), .FIFO_AW(FIFO_AW)) dut (
        .clk(clk), .rst_n(rst_n),
        .c_awid(c_awid), .c_awaddr(c_awaddr), .c_awvalid(c_awvalid), .c_awready(c_awready),
        .c_wdata(c_wdata), .c_wstrb(c_wstrb), .c_wvalid(c_wvalid), .c_wready(c_wready),
        .c_bid(c_bid), .c_bresp(c_bresp), .c_bvalid(c_bvalid), .c_bready(c_bready),
        .c_arid(c_arid), .c_araddr(c_araddr), .c_arvalid(c_arvalid), .c_arready(c_arready),
        .c_rid(c_rid), .c_rdata(c_rdata), .c_rresp(c_rresp), .c_rlast(c_rlast),
        .c_rvalid(c_rvalid), .c_rready(c_rready),
        .m_awid(m_awid), .m_awaddr(m_awaddr), .m_awlen(m_awlen), .m_awsize(m_awsize),
        .m_awburst(m_awburst), .m_awvalid(m_awvalid), .m_awready(m_awready),
        .m_wdata(m_wdata), .m_wstrb(m_wstrb), .m_wlast(m_wlast),
        .m_wvalid(m_wvalid), .m_wready(m_wready),
        .m_bid(m_bid), .m_bresp(m_bresp), .m_bvalid(m_bvalid), .m_bready(m_bready),
        .m_arid(m_arid), .m_araddr(m_araddr), .m_arlen(m_arlen), .m_arsize(m_arsize),
        .m_arburst(m_arburst), .m_arvalid(m_arvalid), .m_arready(m_arready),
        .m_rid(m_rid), .m_rdata(m_rdata), .m_rresp(m_rresp), .m_rlast(m_rlast),
        .m_rvalid(m_rvalid), .m_rready(m_rready),
        .irq_o(irq)
    );

    nexa_axi_sram #(.ID_W(4), .ADDR_BITS(15)) sram (                  // 128 KB
        .clk(clk), .rst_n(rst_n),
        .s_awid(m_awid), .s_awaddr(m_awaddr), .s_awlen(m_awlen), .s_awsize(m_awsize),
        .s_awvalid(s_awvalid), .s_awready(s_awready),
        .s_wdata(m_wdata), .s_wstrb(m_wstrb), .s_wlast(m_wlast),
        .s_wvalid(s_wvalid), .s_wready(s_wready),
        .s_bid(m_bid), .s_bresp(m_bresp), .s_bvalid(s_bvalid), .s_bready(s_bready),
        .s_arid(m_arid), .s_araddr(m_araddr), .s_arlen(m_arlen), .s_arsize(m_arsize),
        .s_arvalid(s_arvalid), .s_arready(s_arready),
        .s_rid(m_rid), .s_rdata(m_rdata), .s_rresp(m_rresp), .s_rlast(m_rlast),
        .s_rvalid(s_rvalid), .s_rready(s_rready)
    );

    reg [31:0] rd_data;
    reg [1:0]  rd_resp, wr_resp;

    task cfg_wr;
        input [15:0] off;
        input [31:0] d;
        begin
            @(posedge clk); #1;
            c_awaddr = off; c_awvalid = 1'b1; c_wdata = d; c_wstrb = 4'hF; c_wvalid = 1'b1;
            @(posedge clk); #1;
            c_awvalid = 1'b0; c_wvalid = 1'b0;
            while (!c_bvalid) begin @(posedge clk); #1; end
            wr_resp = c_bresp;
            @(posedge clk); #1;
        end
    endtask

    task cfg_rd;
        input [15:0] off;
        begin
            @(posedge clk); #1;
            c_araddr = off; c_arvalid = 1'b1;
            @(posedge clk); #1;
            c_arvalid = 1'b0;
            while (!c_rvalid) begin @(posedge clk); #1; end
            rd_data = c_rdata; rd_resp = c_rresp;
            @(posedge clk); #1;
        end
    endtask

    reg [31:0] init_w [0:WORDS-1];
    reg [31:0] exp_w  [0:WORDS-1];
    reg [31:0] runs   [0:63];
    integer i, r, b, n, errors, t;
    reg [31:0] got;

    initial begin
        repeat (20000000) @(posedge clk);
        $display("TB RESULT: FAIL (timeout)");
        $finish;
    end

    initial begin
        $readmemh({`VEC, "mem_init.hex"}, init_w);
        $readmemh({`VEC, "mem_exp.hex"},  exp_w);
        $readmemh({`VEC, "runs.hex"},     runs);
        n = runs[0];
        if (^runs[0] === 1'bx || n < 1) begin
            $display("TB RESULT: FAIL (vectors not found, run gen_vectors.py)");
            $finish;
        end
        for (i = 0; i < WORDS; i = i + 1) begin
            sram.u_mem.g_ram.g_lane[0].lane[i] = init_w[i][7:0];
            sram.u_mem.g_ram.g_lane[1].lane[i] = init_w[i][15:8];
            sram.u_mem.g_ram.g_lane[2].lane[i] = init_w[i][23:16];
            sram.u_mem.g_ram.g_lane[3].lane[i] = init_w[i][31:24];
        end
        repeat (5) @(posedge clk);
        #1 rst_n = 1'b1;
        repeat (3) @(posedge clk);
        errors = 0;

        for (r = 0; r < n; r = r + 1) begin
            cfg_wr(16'h04, 32'h6);                      // clear DONE / ERR
            cfg_wr(16'h08, runs[1 + 6*r + 0]);          // IN_ADDR
            cfg_wr(16'h0C, runs[1 + 6*r + 1]);          // WGT_ADDR
            cfg_wr(16'h10, runs[1 + 6*r + 2]);          // BIAS_ADDR
            cfg_wr(16'h14, runs[1 + 6*r + 3]);          // OUT_ADDR
            cfg_wr(16'h18, runs[1 + 6*r + 4]);          // DIM
            cfg_wr(16'h1C, runs[1 + 6*r + 5]);          // QUANT
            cfg_wr(16'h00, 32'h1);                      // START
            cfg_rd(16'h04);
            while (!rd_data[1]) begin
                repeat (100) @(posedge clk);
                cfg_rd(16'h04);
            end
            if (rd_data[2]) begin
                errors = errors + 1;
                $display("FAIL: run %0d reported ERR", r);
            end
            cfg_rd(16'h24);
            $display("     run %0d done, %0d cycles", r, rd_data);
        end

        t = 0;                                          // mismatching bytes
        for (i = 0; i < WORDS; i = i + 1) begin
            got = {sram.u_mem.g_ram.g_lane[3].lane[i], sram.u_mem.g_ram.g_lane[2].lane[i],
                   sram.u_mem.g_ram.g_lane[1].lane[i], sram.u_mem.g_ram.g_lane[0].lane[i]};
            for (b = 0; b < 4; b = b + 1)
                if (got[8*b +: 8] !== exp_w[i][8*b +: 8]) begin
                    t = t + 1;
                    if (t <= 10)
                        $display("FAIL: byte 0x%05h got 0x%02h expected 0x%02h",
                                 4*i + b, got[8*b +: 8], exp_w[i][8*b +: 8]);
                end
        end
        errors = errors + t;
        $display(" runs : %0d   bytes compared : %0d   errors : %0d", n, 4*WORDS, errors);
        if (errors == 0) $display("TB RESULT: PASS - RTL matches reference model");
        else             $display("TB RESULT: FAIL - RTL differs from reference model");
        $finish;
    end

endmodule
