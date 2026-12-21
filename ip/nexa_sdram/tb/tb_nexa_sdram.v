`timescale 1ns/1ps

module tb_nexa_sdram;

    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg rst_n = 1'b0;

    // ------------------------------------------------------------------
    // DUT1: 16-bit SDR SDRAM, CAS_LAT=2, BA=2, ROW=13, COL=10 (64 MB)
    // ------------------------------------------------------------------
    reg  [3:0]  s_awid = 4'd0, s_arid = 4'd0;
    reg  [31:0] s_awaddr = 32'd0, s_wdata = 32'd0, s_araddr = 32'd0;
    reg  [7:0]  s_awlen = 8'd0, s_arlen = 8'd0;
    reg  [2:0]  s_awsize = 3'd2, s_arsize = 3'd2;
    reg  [3:0]  s_wstrb = 4'hF;
    reg         s_awvalid = 1'b0, s_wlast = 1'b0, s_wvalid = 1'b0;
    reg         s_bready = 1'b1, s_arvalid = 1'b0, s_rready = 1'b1;
    wire        s_awready, s_wready, s_bvalid, s_arready, s_rlast, s_rvalid;
    wire [3:0]  s_bid, s_rid;
    wire [1:0]  s_bresp, s_rresp;
    wire [31:0] s_rdata;

    wire        sd_cke, sd_cs_n, sd_ras_n, sd_cas_n, sd_we_n, sd_dq_oe;
    wire [1:0]  sd_ba, sd_dqm;
    wire [12:0] sd_addr;
    wire [15:0] sd_dq_o, sd_dq_m_o;
    wire        sd_dq_m_oe;
    wire [15:0] sd_dq_bus = sd_dq_oe ? sd_dq_o : (sd_dq_m_oe ? sd_dq_m_o : 16'hZZZZ);
    wire        init_done, busy;

    nexa_sdram #(
        .ADDR_W(32), .DATA_W(32), .ID_W(4),
        .DQ_W(16), .BA_W(2), .ROW_W(13), .COL_W(10),
        .CAS_LAT(2), .INIT_WAIT_CYCLES(16), .T_REF_CYCLES(120),
        .T_RP(2), .T_RCD(2), .T_RFC(4), .T_MRD(2), .T_WR(2),
        .CHECK_RANGE(1), .WINDOW_BITS(30)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .s_awid(s_awid), .s_awaddr(s_awaddr), .s_awlen(s_awlen),
        .s_awsize(s_awsize), .s_awvalid(s_awvalid), .s_awready(s_awready),
        .s_wdata(s_wdata), .s_wstrb(s_wstrb), .s_wlast(s_wlast),
        .s_wvalid(s_wvalid), .s_wready(s_wready),
        .s_bid(s_bid), .s_bresp(s_bresp), .s_bvalid(s_bvalid), .s_bready(s_bready),
        .s_arid(s_arid), .s_araddr(s_araddr), .s_arlen(s_arlen),
        .s_arsize(s_arsize), .s_arvalid(s_arvalid), .s_arready(s_arready),
        .s_rid(s_rid), .s_rdata(s_rdata), .s_rresp(s_rresp),
        .s_rlast(s_rlast), .s_rvalid(s_rvalid), .s_rready(s_rready),
        .sdram_cke_o(sd_cke), .sdram_cs_n_o(sd_cs_n), .sdram_ras_n_o(sd_ras_n),
        .sdram_cas_n_o(sd_cas_n), .sdram_we_n_o(sd_we_n),
        .sdram_ba_o(sd_ba), .sdram_addr_o(sd_addr), .sdram_dqm_o(sd_dqm),
        .sdram_dq_i(sd_dq_bus), .sdram_dq_o(sd_dq_o), .sdram_dq_oe_o(sd_dq_oe),
        .init_done_o(init_done), .busy_o(busy)
    );

    nexa_sdram_model #(
        .DQ_W(16), .BA_W(2), .ROW_W(13), .COL_W(10), .MEM_WORDS(16384)
    ) u_sdram_m1 (
        .clk(clk), .cke_i(sd_cke), .cs_n_i(sd_cs_n), .ras_n_i(sd_ras_n),
        .cas_n_i(sd_cas_n), .we_n_i(sd_we_n), .ba_i(sd_ba), .addr_i(sd_addr),
        .dqm_i(sd_dqm), .dq_i(sd_dq_bus), .dq_o(sd_dq_m_o), .dq_oe_o(sd_dq_m_oe)
    );

    // ------------------------------------------------------------------
    // DUT2: Wide 32-bit SDR SDRAM, CAS_LAT=3, BA=2, ROW=12, COL=8
    // ------------------------------------------------------------------
    reg  [31:0] w_awaddr = 32'd0, w_wdata = 32'd0, w_araddr = 32'd0;
    reg  [3:0]  w_wstrb = 4'hF;
    reg         w_awvalid = 1'b0, w_wlast = 1'b0, w_wvalid = 1'b0, w_arvalid = 1'b0;
    wire        w_awready, w_wready, w_bvalid, w_arready, w_rlast, w_rvalid;
    wire [1:0]  w_bresp, w_rresp;
    wire [31:0] w_rdata;
    wire [3:0]  w_bid, w_rid;
    wire        w_cke, w_cs_n, w_ras_n, w_cas_n, w_we_n, w_dq_oe, w_init_done, w_busy;
    wire [1:0]  w_ba;
    wire [3:0]  w_dqm;
    wire [11:0] w_addr;
    wire [31:0] w_dq_o, w_dq_m_o;
    wire        w_dq_m_oe;

    nexa_sdram #(
        .ADDR_W(32), .DATA_W(32), .ID_W(4),
        .DQ_W(32), .BA_W(2), .ROW_W(12), .COL_W(8),
        .CAS_LAT(3), .INIT_WAIT_CYCLES(8), .T_REF_CYCLES(200),
        .T_RP(1), .T_RCD(1), .T_RFC(2), .T_MRD(1), .T_WR(1),
        .CHECK_RANGE(1), .WINDOW_BITS(30)
    ) dut2 (
        .clk(clk), .rst_n(rst_n),
        .s_awid(4'd1), .s_awaddr(w_awaddr), .s_awlen(8'd0),
        .s_awsize(3'd2), .s_awvalid(w_awvalid), .s_awready(w_awready),
        .s_wdata(w_wdata), .s_wstrb(w_wstrb), .s_wlast(w_wlast),
        .s_wvalid(w_wvalid), .s_wready(w_wready),
        .s_bid(w_bid), .s_bresp(w_bresp), .s_bvalid(w_bvalid), .s_bready(1'b1),
        .s_arid(4'd1), .s_araddr(w_araddr), .s_arlen(8'd0),
        .s_arsize(3'd2), .s_arvalid(w_arvalid), .s_arready(w_arready),
        .s_rid(w_rid), .s_rdata(w_rdata), .s_rresp(w_rresp),
        .s_rlast(w_rlast), .s_rvalid(w_rvalid), .s_rready(1'b1),
        .sdram_cke_o(w_cke), .sdram_cs_n_o(w_cs_n), .sdram_ras_n_o(w_ras_n),
        .sdram_cas_n_o(w_cas_n), .sdram_we_n_o(w_we_n),
        .sdram_ba_o(w_ba), .sdram_addr_o(w_addr), .sdram_dqm_o(w_dqm),
        .sdram_dq_i(w_dq_m_o), .sdram_dq_o(w_dq_o), .sdram_dq_oe_o(w_dq_oe),
        .init_done_o(w_init_done), .busy_o(w_busy)
    );

    nexa_sdram_model #(
        .DQ_W(32), .BA_W(2), .ROW_W(12), .COL_W(8), .MEM_WORDS(4096)
    ) u_sdram_m2 (
        .clk(clk), .cke_i(w_cke), .cs_n_i(w_cs_n), .ras_n_i(w_ras_n),
        .cas_n_i(w_cas_n), .we_n_i(w_we_n), .ba_i(w_ba), .addr_i(w_addr),
        .dqm_i(w_dqm), .dq_i(w_dq_o), .dq_o(w_dq_m_o), .dq_oe_o(w_dq_m_oe)
    );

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

    task axi_wr32;
        input [31:0] a, d;
        input [3:0]  st;
        output [1:0] resp;
        integer t;
        begin
            @(posedge clk); #1;
            s_awid = 4'hA; s_awaddr = a; s_awlen = 8'd0; s_awsize = 3'd2; s_awvalid = 1'b1;
            #1;
            t = 0;
            while (!s_awready && t < 500) begin @(posedge clk); #1; t = t + 1; end
            check(t < 500, "axi_wr32 awready timeout");
            @(posedge clk); #1; s_awvalid = 1'b0;
            s_wdata = d; s_wstrb = st; s_wlast = 1'b1; s_wvalid = 1'b1;
            #1;
            t = 0;
            while (!s_wready && t < 500) begin @(posedge clk); #1; t = t + 1; end
            check(t < 500, "axi_wr32 wready timeout");
            @(posedge clk); #1; s_wvalid = 1'b0; s_wlast = 1'b0;
            t = 0;
            while (!s_bvalid && t < 500) begin @(posedge clk); #1; t = t + 1; end
            check(t < 500, "axi_wr32 bvalid timeout");
            check_eq(s_bid, 4'hA, "axi_wr32 BID");
            resp = s_bresp;
        end
    endtask

    task axi_rd32;
        input  [31:0] a;
        output [31:0] d;
        output [1:0]  resp;
        integer t;
        begin
            @(posedge clk); #1;
            s_arid = 4'h5; s_araddr = a; s_arlen = 8'd0; s_arsize = 3'd2; s_arvalid = 1'b1;
            #1;
            t = 0;
            while (!s_arready && t < 500) begin @(posedge clk); #1; t = t + 1; end
            check(t < 500, "axi_rd32 arready timeout");
            @(posedge clk); #1; s_arvalid = 1'b0;
            t = 0;
            while (!s_rvalid && t < 500) begin @(posedge clk); #1; t = t + 1; end
            check(t < 500, "axi_rd32 rvalid timeout");
            check_eq(s_rid, 4'h5, "axi_rd32 RID");
            check(s_rlast === 1'b1, "axi_rd32 RLAST");
            d = s_rdata; resp = s_rresp;
        end
    endtask

    integer i, t;
    reg [31:0] rd;
    reg [1:0]  rsp;
    reg [31:0] exp;

    initial begin
        repeat (6) @(posedge clk);
        rst_n = 1'b1;

        // ------------------------------------------------------------------
        // T1: Initialization sequence
        // ------------------------------------------------------------------
        $display("T1: SDRAM power-up JEDEC initialization");
        t = 0;
        while (!init_done && t < 200) begin @(posedge clk); #1; t = t + 1; end
        check(init_done === 1'b1, "DUT1 init_done asserted");
        check(u_sdram_m1.mrs_done_q === 1'b1 && u_sdram_m1.cl_q == 3'd2, "Model1 MRS CL=2 latched");
        check(u_sdram_m1.init_ref_q >= 16'd2, "Model1 received >=2 init AUTO_REFRESHes");

        // ------------------------------------------------------------------
        // T2: Single 32-bit WR/RD + partial byte strobes (DQM)
        // ------------------------------------------------------------------
        $display("T2: Single WR32/RD32 & byte strobes (DQM)");
        axi_wr32(32'h8000_0040, 32'hCAFE_BABE, 4'hF, rsp); check_eq(rsp, 2'b00, "WR32 OKAY");
        axi_wr32(32'h8000_0040, 32'h1234_5678, 4'b0101, rsp); check_eq(rsp, 2'b00, "WR32 partial strobe OKAY");
        axi_rd32(32'h8000_0040, rd, rsp);
        check_eq(rsp, 2'b00, "RD32 OKAY");
        check_eq(rd, 32'hCA34_BA78, "RD32 respects DQM byte strobes");

        // ------------------------------------------------------------------
        // T3: Multi-beat INCR burst crossing row/bank boundary (0x8000_07F0 -> 8 words)
        //     COL=10, DQ_W=16 -> row size = 2^11 = 2048 bytes (0x800)!
        //     Starting at 0x8000_07F0 for 8 words crosses 0x8000_0800 (bank 0 -> bank 1)!
        // ------------------------------------------------------------------
        $display("T3: Multi-beat INCR burst across bank/row boundary + stall");
        @(posedge clk); #1;
        s_awid = 4'h3; s_awaddr = 32'h8000_07F0; s_awlen = 8'd7; s_awsize = 3'd2; s_awvalid = 1'b1; #1;
        t = 0; while (!s_awready && t < 500) begin @(posedge clk); #1; t = t + 1; end
        @(posedge clk); #1; s_awvalid = 1'b0;
        for (i = 0; i < 8; i = i + 1) begin
            s_wdata = 32'hA000_1000 + i; s_wstrb = 4'hF; s_wlast = (i == 7); s_wvalid = 1'b1; #1;
            t = 0; while (!s_wready && t < 500) begin @(posedge clk); #1; t = t + 1; end
            check(t < 500, "burst wready timeout");
            @(posedge clk); #1;
        end
        s_wvalid = 1'b0; s_wlast = 1'b0;
        t = 0; while (!s_bvalid && t < 500) begin @(posedge clk); #1; t = t + 1; end
        check_eq(s_bresp, 2'b00, "WR burst OKAY");

        // Read back burst with occasional s_rready=0 backpressure
        @(posedge clk); #1;
        s_arid = 4'h4; s_araddr = 32'h8000_07F0; s_arlen = 8'd7; s_arsize = 3'd2; s_arvalid = 1'b1; #1;
        t = 0; while (!s_arready && t < 500) begin @(posedge clk); #1; t = t + 1; end
        @(posedge clk); #1; s_arvalid = 1'b0;
        for (i = 0; i < 8; i = i + 1) begin
            s_rready = 1'b0;
            t = 0; while (!s_rvalid && t < 500) begin @(posedge clk); #1; t = t + 1; end
            check(t < 500, "burst rvalid timeout");
            // Stall 1 cycle on even beats before accepting
            if ((i & 1) == 0) @(posedge clk); #1;
            s_rready = 1'b1;
            check_eq(s_rresp, 2'b00, "RD burst RRESP");
            check(s_rlast === (i == 7), "RD burst RLAST");
            exp = 32'hA000_1000 + i;
            check_eq(s_rdata, exp, "RD burst cross-bank data");
            @(posedge clk); #1;
        end
        s_rready = 1'b1;

        // ------------------------------------------------------------------
        // T4: Out-of-range CHECK_RANGE -> SLVERR (64 MB limit = 0x8400_0000)
        // ------------------------------------------------------------------
        $display("T4: Out-of-range CHECK_RANGE -> SLVERR");
        axi_wr32(32'h8400_0000, 32'hDEAD_BEEF, 4'hF, rsp);
        check_eq(rsp, 2'b10, "OOB write -> SLVERR");
        axi_rd32(32'h8400_0000, rd, rsp);
        check_eq(rsp, 2'b10, "OOB read -> SLVERR");
        check_eq(rd, 32'd0,  "OOB read returns 0");

        // ------------------------------------------------------------------
        // T5: Periodic AUTO_REFRESH check
        // ------------------------------------------------------------------
        $display("T5: Periodic AUTO_REFRESH");
        repeat (150) @(posedge clk);
        check(u_sdram_m1.ref_cnt_q >= 16'd1, "Periodic AUTO_REFRESH issued");
        // Verify data retention after refresh
        axi_rd32(32'h8000_0040, rd, rsp);
        check_eq(rd, 32'hCA34_BA78, "Data intact after periodic refresh");

        // ------------------------------------------------------------------
        // T6: DUT2 (DQ_W=32, CAS_LAT=3) verification
        // ------------------------------------------------------------------
        $display("T6: Wide DQ_W=32, CAS_LAT=3 instance");
        t = 0; while (!w_init_done && t < 200) begin @(posedge clk); #1; t = t + 1; end
        check(w_init_done === 1'b1 && u_sdram_m2.cl_q == 3'd3, "DUT2 init & CL=3");

        @(posedge clk); #1;
        w_awaddr = 32'h8000_0100; w_awvalid = 1'b1; #1;
        t = 0; while (!w_awready && t < 500) begin @(posedge clk); #1; t = t + 1; end
        @(posedge clk); #1; w_awvalid = 1'b0;
        w_wdata = 32'h55AA_33CC; w_wstrb = 4'hF; w_wlast = 1'b1; w_wvalid = 1'b1; #1;
        t = 0; while (!w_wready && t < 500) begin @(posedge clk); #1; t = t + 1; end
        @(posedge clk); #1; w_wvalid = 1'b0; w_wlast = 1'b0;
        t = 0; while (!w_bvalid && t < 500) begin @(posedge clk); #1; t = t + 1; end
        check_eq(w_bresp, 2'b00, "DUT2 WR32 OKAY");

        @(posedge clk); #1;
        w_araddr = 32'h8000_0100; w_arvalid = 1'b1; #1;
        t = 0; while (!w_arready && t < 500) begin @(posedge clk); #1; t = t + 1; end
        @(posedge clk); #1; w_arvalid = 1'b0;
        t = 0; while (!w_rvalid && t < 500) begin @(posedge clk); #1; t = t + 1; end
        check_eq(w_rresp, 2'b00, "DUT2 RD32 OKAY");
        check_eq(w_rdata, 32'h55AA_33CC, "DUT2 RD32 CL=3 data matches");

        repeat (10) @(posedge clk);
        if (errors == 0) $display("TB RESULT: PASS");
        else             $display("TB RESULT: FAIL (%0d errors)", errors);
        $finish;
    end

endmodule
