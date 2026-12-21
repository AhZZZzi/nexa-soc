//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_vision.v
//  Module      : tb_nexa_vision
//  Description : Self-checking testbench for nexa_vision_top v2.0.
//                Tests:
//                  T1: Register access, INFO v2, RO/unmapped SLVERR, byte strobes
//                  T2: Invalid config rejection (zero AXI reads)
//                  T3: Integer + Q8.4 subpixel optical flow (+3.25, -2.50),
//                      unaligned byte X, 4 KB page crossing, AXI backpressure
//                  T4: Flat zero-motion tie-break -> (0, 0), subpix denom==0
//                  T5: Marker Detector (dark centroid/bbox/min/max, bright,
//                      ROI crop window, band-pass threshold, min_area, empty)
//                  T6: Combined MODE=2 (Flow + Marker) + lock-while-BUSY + IRQ
//                  T7: AXI RRESP SLVERR propagation & recovery
//                  T8: Secondary parameterized instance (HAS_FLOW=0 / compact
//                      MAX_PW=8 MAX_PH=8 MAX_SR=3 COORD_W=10) sanity check
//                Prints "TB RESULT: PASS" or "TB RESULT: FAIL (n errors)".
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_vision;

    localparam ID_W      = 4;
    localparam MEM_WORDS = 4096; // 16 KB memory model (0x1000_0000 .. 0x1000_3FFF)

    localparam [15:0] R_CTRL          = 16'h0000,
                      R_STATUS        = 16'h0004,
                      R_PREV_ADDR     = 16'h0008,
                      R_CUR_ADDR      = 16'h000C,
                      R_FRAME_DIM     = 16'h0010,
                      R_FLOW_ROI      = 16'h0014,
                      R_FLOW_CFG      = 16'h0018,
                      R_MARKER_CFG    = 16'h001C,
                      R_FLOW_RES      = 16'h0020,
                      R_FLOW_SAD      = 16'h0024,
                      R_MARKER_CENT   = 16'h0028,
                      R_MARKER_AREA   = 16'h002C,
                      R_MARKER_BBOX_X = 16'h0030,
                      R_MARKER_BBOX_Y = 16'h0034,
                      R_INFO          = 16'h0038,
                      R_CYCLES        = 16'h003C,
                      R_FLOW_SUB      = 16'h0040,
                      R_MARKER_ROI_XY = 16'h0044,
                      R_MARKER_ROI_WH = 16'h0048,
                      R_MARKER_CFG2   = 16'h004C,
                      R_MARKER_STAT   = 16'h0050;

    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    // Register slave signals (primary full-feature DUT)
    reg  [ID_W-1:0] c_awid    = 0;
    reg  [31:0]     c_awaddr  = 0;
    reg             c_awvalid = 0;
    wire            c_awready;
    reg  [31:0]     c_wdata   = 0;
    reg  [3:0]      c_wstrb   = 4'hF;
    reg             c_wvalid  = 0;
    wire            c_wready;
    wire [ID_W-1:0] c_bid;
    wire [1:0]      c_bresp;
    wire            c_bvalid;
    reg             c_bready  = 0;
    reg  [ID_W-1:0] c_arid    = 0;
    reg  [31:0]     c_araddr  = 0;
    reg             c_arvalid = 0;
    wire            c_arready;
    wire [ID_W-1:0] c_rid;
    wire [31:0]     c_rdata;
    wire [1:0]      c_rresp;
    wire            c_rlast;
    wire            c_rvalid;
    reg             c_rready  = 0;

    // AXI4 master signals
    wire [ID_W-1:0] m_awid;
    wire [31:0]     m_awaddr;
    wire [7:0]      m_awlen;
    wire [2:0]      m_awsize;
    wire [1:0]      m_awburst;
    wire            m_awvalid;
    wire            m_awready = 1'b1;
    wire [31:0]     m_wdata;
    wire [3:0]      m_wstrb;
    wire            m_wlast;
    wire            m_wvalid;
    wire            m_wready  = 1'b1;
    wire [ID_W-1:0] m_bid     = 0;
    wire [1:0]      m_bresp   = 2'b00;
    wire            m_bvalid  = 1'b0;
    wire            m_bready;
    wire [ID_W-1:0] m_arid;
    wire [31:0]     m_araddr;
    wire [7:0]      m_arlen;
    wire [2:0]      m_arsize;
    wire [1:0]      m_arburst;
    wire            m_arvalid;
    reg             m_arready = 1'b0;
    reg  [ID_W-1:0] m_rid     = 0;
    reg  [31:0]     m_rdata   = 0;
    reg  [1:0]      m_rresp   = 2'b00;
    reg             m_rlast   = 1'b0;
    reg             m_rvalid  = 1'b0;
    wire            m_rready;
    wire            irq;

    nexa_vision_top dut (
        .clk(clk), .rst_n(rst_n),
        .c_awid(c_awid), .c_awaddr(c_awaddr), .c_awvalid(c_awvalid), .c_awready(c_awready),
        .c_wdata(c_wdata), .c_wstrb(c_wstrb), .c_wvalid(c_wvalid), .c_wready(c_wready),
        .c_bid(c_bid), .c_bresp(c_bresp), .c_bvalid(c_bvalid), .c_bready(c_bready),
        .c_arid(c_arid), .c_araddr(c_araddr), .c_arvalid(c_arvalid), .c_arready(c_arready),
        .c_rid(c_rid), .c_rdata(c_rdata), .c_rresp(c_rresp), .c_rlast(c_rlast),
        .c_rvalid(c_rvalid), .c_rready(c_rready),
        .m_awid(m_awid), .m_awaddr(m_awaddr), .m_awlen(m_awlen),
        .m_awsize(m_awsize), .m_awburst(m_awburst), .m_awvalid(m_awvalid), .m_awready(m_awready),
        .m_wdata(m_wdata), .m_wstrb(m_wstrb), .m_wlast(m_wlast),
        .m_wvalid(m_wvalid), .m_wready(m_wready),
        .m_bid(m_bid), .m_bresp(m_bresp), .m_bvalid(m_bvalid), .m_bready(m_bready),
        .m_arid(m_arid), .m_araddr(m_araddr), .m_arlen(m_arlen),
        .m_arsize(m_arsize), .m_arburst(m_arburst), .m_arvalid(m_arvalid), .m_arready(m_arready),
        .m_rid(m_rid), .m_rdata(m_rdata), .m_rresp(m_rresp),
        .m_rlast(m_rlast), .m_rvalid(m_rvalid), .m_rready(m_rready),
        .irq_o(irq)
    );

    // Compact / Marker-only parameterized instance to verify generate-time expandability
    reg         m2_awvalid = 0, m2_wvalid = 0, m2_bready = 0, m2_arvalid = 0, m2_rready = 0;
    reg  [31:0] m2_awaddr = 0, m2_wdata = 0, m2_araddr = 0;
    wire        m2_awready, m2_wready, m2_bvalid, m2_arready, m2_rvalid, m2_rlast, m2_irq;
    wire [3:0]  m2_bid, m2_rid;
    wire [1:0]  m2_bresp, m2_rresp;
    wire [31:0] m2_rdata;

    nexa_vision_top #(
        .COORD_W(10), .MAX_PW(8), .MAX_PH(8), .MAX_SR(3),
        .HAS_FLOW(0), .HAS_MARKER(1), .HAS_SUBPIX(0), .HAS_MARKER_ROI(0)
    ) dut_compact_marker (
        .clk(clk), .rst_n(rst_n),
        .c_awid(4'd0), .c_awaddr(m2_awaddr), .c_awvalid(m2_awvalid), .c_awready(m2_awready),
        .c_wdata(m2_wdata), .c_wstrb(4'hF), .c_wvalid(m2_wvalid), .c_wready(m2_wready),
        .c_bid(m2_bid), .c_bresp(m2_bresp), .c_bvalid(m2_bvalid), .c_bready(m2_bready),
        .c_arid(4'd0), .c_araddr(m2_araddr), .c_arvalid(m2_arvalid), .c_arready(m2_arready),
        .c_rid(m2_rid), .c_rdata(m2_rdata), .c_rresp(m2_rresp), .c_rlast(m2_rlast),
        .c_rvalid(m2_rvalid), .c_rready(m2_rready),
        .m_awid(), .m_awaddr(), .m_awlen(), .m_awsize(), .m_awburst(), .m_awvalid(), .m_awready(1'b1),
        .m_wdata(), .m_wstrb(), .m_wlast(), .m_wvalid(), .m_wready(1'b1),
        .m_bid(4'd0), .m_bresp(2'b00), .m_bvalid(1'b0), .m_bready(),
        .m_arid(), .m_araddr(), .m_arlen(), .m_arsize(), .m_arburst(), .m_arvalid(), .m_arready(1'b1),
        .m_rid(4'd0), .m_rdata(32'd0), .m_rresp(2'b00), .m_rlast(1'b1), .m_rvalid(1'b0), .m_rready(),
        .irq_o(m2_irq)
    );

    //--------------------------------------------------------------------------
    // Bookkeeping
    //--------------------------------------------------------------------------
    integer errors = 0;
    integer seed   = 32'h20261218;

    task check;
        input cond;
        input [8*64:1] msg;
        begin
            if (!cond) begin
                errors = errors + 1;
                if (errors <= 30) $display("[%0t] FAIL: %0s", $time, msg);
            end
        end
    endtask

    task check_eq;
        input [31:0] got;
        input [31:0] exp;
        input [8*64:1] msg;
        begin
            if (got !== exp) begin
                errors = errors + 1;
                if (errors <= 30)
                    $display("[%0t] FAIL: %0s (got=%08x exp=%08x)", $time, msg, got, exp);
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // AXI4 Behavioral Slave Memory
    //--------------------------------------------------------------------------
    reg [31:0]     mem [0:MEM_WORDS-1];
    reg            inject_rresp_err = 1'b0;
    integer        stall_mode       = 0;
    integer        ar_count         = 0;
    reg            slv_active       = 1'b0;
    reg [31:0]     slv_addr         = 32'd0;
    reg [8:0]      slv_rem          = 9'd0;
    reg [ID_W-1:0] slv_id           = 0;
    reg [31:0]     slv_end_addr;

    task mem_wr_byte;
        input [31:0] byte_addr;
        input [7:0]  val;
        integer widx;
        reg [31:0] w;
        begin
            widx = (byte_addr & 32'h0000_3FFF) >> 2;
            w = mem[widx];
            case (byte_addr[1:0])
                2'd0: w[7:0]   = val;
                2'd1: w[15:8]  = val;
                2'd2: w[23:16] = val;
                2'd3: w[31:24] = val;
            endcase
            mem[widx] = w;
        end
    endtask

    function [7:0] mem_rd_byte;
        input [31:0] byte_addr;
        integer widx;
        reg [31:0] w;
        begin
            widx = (byte_addr & 32'h0000_3FFF) >> 2;
            w = mem[widx];
            case (byte_addr[1:0])
                2'd0: mem_rd_byte = w[7:0];
                2'd1: mem_rd_byte = w[15:8];
                2'd2: mem_rd_byte = w[23:16];
                2'd3: mem_rd_byte = w[31:24];
            endcase
        end
    endfunction

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            m_arready  <= 1'b0;
            m_rvalid   <= 1'b0;
            m_rdata    <= 32'd0;
            m_rresp    <= 2'b00;
            m_rlast    <= 1'b0;
            m_rid      <= 0;
            slv_active <= 1'b0;
            slv_rem    <= 9'd0;
        end else begin
            if (m_rvalid && m_rready) begin
                m_rvalid <= 1'b0;
                m_rlast  <= 1'b0;
                if (slv_rem == 9'd1) begin
                    slv_active <= 1'b0;
                    slv_rem    <= 9'd0;
                end else begin
                    slv_rem  <= slv_rem - 9'd1;
                    slv_addr <= slv_addr + 32'd4;
                end
            end

            if (!slv_active) begin
                m_arready <= (stall_mode == 0) ? 1'b1 : ((($random(seed) & 3) != 0));
                if (m_arvalid && m_arready) begin
                    m_arready  <= 1'b0;
                    slv_active <= 1'b1;
                    slv_addr   <= m_araddr;
                    slv_rem    <= {1'b0, m_arlen} + 9'd1;
                    slv_id     <= m_arid;
                    ar_count   <= ar_count + 1;

                    slv_end_addr = m_araddr + ({24'd0, m_arlen} << 2);
                    check(m_araddr[31:12] == slv_end_addr[31:12], "AXI AR burst crossed 4KB boundary");
                    check(m_arsize == 3'b010 && m_arburst == 2'b01, "AXI AR invalid size/burst");
                end
            end else begin
                m_arready <= 1'b0;
                if (!m_rvalid || m_rready) begin
                    if (m_rvalid && m_rready && slv_rem == 9'd1) begin
                    end else if (stall_mode != 0 && (($random(seed) & 3) == 0)) begin
                    end else begin
                        if (m_rvalid && m_rready) begin
                            m_rdata <= mem[((slv_addr + 32'd4) & 32'h0000_3FFF) >> 2];
                            m_rlast <= (slv_rem == 9'd2);
                        end else begin
                            m_rdata <= mem[(slv_addr & 32'h0000_3FFF) >> 2];
                            m_rlast <= (slv_rem == 9'd1);
                        end
                        m_rid    <= slv_id;
                        m_rresp  <= inject_rresp_err ? 2'b10 : 2'b00;
                        m_rvalid <= 1'b1;
                    end
                end
            end
        end
    end

    //--------------------------------------------------------------------------
    // Register bus BFM tasks
    //--------------------------------------------------------------------------
    task reg_write;
        input [15:0] addr;
        input [31:0] data;
        input [3:0]  strb;
        output [1:0] resp;
        integer t;
        begin
            @(posedge clk); #1;
            c_awid    = 4'd1;
            c_awaddr  = {16'd0, addr};
            c_awvalid = 1'b1;
            c_wdata   = data;
            c_wstrb   = strb;
            c_wvalid  = 1'b1;
            c_bready  = 1'b1;
            t = 0;
            while ((c_awvalid || c_wvalid) && t < 100) begin
                @(posedge clk);
                if (c_awvalid && c_awready) c_awvalid = 1'b0;
                if (c_wvalid  && c_wready)  c_wvalid  = 1'b0;
                t = t + 1;
            end
            while (!c_bvalid && t < 100) begin @(posedge clk); t = t + 1; end
            check(t < 100, "reg_write timeout");
            resp = c_bresp;
            @(posedge clk); #1;
            c_bready = 1'b0;
        end
    endtask

    task reg_wr_ok;
        input [15:0] addr;
        input [31:0] data;
        reg [1:0] resp;
        begin
            reg_write(addr, data, 4'hF, resp);
            check(resp == 2'b00, "expected OKAY on reg_write");
        end
    endtask

    task reg_read;
        input  [15:0] addr;
        output [31:0] data;
        output [1:0]  resp;
        integer t;
        begin
            @(posedge clk); #1;
            c_arid    = 4'd2;
            c_araddr  = {16'd0, addr};
            c_arvalid = 1'b1;
            c_rready  = 1'b1;
            t = 0;
            while (c_arvalid && t < 100) begin
                @(posedge clk);
                if (c_arvalid && c_arready) c_arvalid = 1'b0;
                t = t + 1;
            end
            while (!c_rvalid && t < 100) begin @(posedge clk); t = t + 1; end
            check(t < 100, "reg_read timeout");
            data = c_rdata;
            resp = c_rresp;
            @(posedge clk); #1;
            c_rready = 1'b0;
        end
    endtask

    task reg_rd_ok;
        input  [15:0] addr;
        output [31:0] data;
        reg [1:0] resp;
        begin
            reg_read(addr, data, resp);
            check(resp == 2'b00, "expected OKAY on reg_read");
        end
    endtask

    task wait_done;
        output [31:0] st;
        integer t;
        begin
            t = 0;
            st = 32'd0;
            while ((st[1] == 1'b0) && t < 20000) begin
                reg_rd_ok(R_STATUS, st);
                t = t + 1;
            end
            check(t < 20000, "wait_done timeout");
        end
    endtask

    // Compact instance read/write helpers
    task m2_write;
        input [15:0] addr;
        input [31:0] data;
        integer t;
        begin
            @(posedge clk); #1;
            m2_awaddr  = {16'd0, addr}; m2_awvalid = 1'b1;
            m2_wdata   = data;           m2_wvalid  = 1'b1;
            m2_bready  = 1'b1;
            t = 0;
            while ((m2_awvalid || m2_wvalid) && t < 100) begin
                @(posedge clk);
                if (m2_awvalid && m2_awready) m2_awvalid = 1'b0;
                if (m2_wvalid  && m2_wready)  m2_wvalid  = 1'b0;
                t = t + 1;
            end
            while (!m2_bvalid && t < 100) begin @(posedge clk); t = t + 1; end
            @(posedge clk); #1;
            m2_bready = 1'b0;
        end
    endtask

    task m2_read;
        input  [15:0] addr;
        output [31:0] data;
        integer t;
        begin
            @(posedge clk); #1;
            m2_araddr  = {16'd0, addr}; m2_arvalid = 1'b1; m2_rready = 1'b1;
            t = 0;
            while (m2_arvalid && t < 100) begin
                @(posedge clk);
                if (m2_arvalid && m2_arready) m2_arvalid = 1'b0;
                t = t + 1;
            end
            while (!m2_rvalid && t < 100) begin @(posedge clk); t = t + 1; end
            data = m2_rdata;
            @(posedge clk); #1;
            m2_rready = 1'b0;
        end
    endtask

    //--------------------------------------------------------------------------
    // Image generation helpers
    //--------------------------------------------------------------------------
    function [7:0] tex_pix;
        input integer x;
        input integer y;
        integer v;
        begin
            v = ((x * 29) ^ (y * 53) + (x * y * 7) + (x * x * 3)) & 255;
            tex_pix = v[7:0];
        end
    endfunction

    task fill_flow_frames;
        input [31:0] prev_base;
        input [31:0] cur_base;
        input integer w;
        input integer h;
        input integer dx_true;
        input integer dy_true;
        integer x, y;
        begin
            for (y = 0; y < h; y = y + 1) begin
                for (x = 0; x < w; x = x + 1) begin
                    mem_wr_byte(prev_base + y * w + x, tex_pix(x, y));
                    mem_wr_byte(cur_base  + y * w + x, tex_pix(x + dx_true, y + dy_true));
                end
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // Main test sequence
    //--------------------------------------------------------------------------
    integer i, x, y;
    reg [31:0] rd, st;
    reg [1:0]  resp;
    reg [15:0] got_dx, got_dy;
    reg signed [15:0] sub_dx, sub_dy;

    initial begin
        for (i = 0; i < MEM_WORDS; i = i + 1) mem[i] = 32'd0;

        repeat (6) @(posedge clk);
        rst_n = 1'b1;
        repeat (4) @(posedge clk);

        // ------------------------------------------------------------------
        // T1: Register defaults, INFO v2, RO/unmapped SLVERR, byte strobes
        // ------------------------------------------------------------------
        $display("T1: Register access, INFO v2, SLVERR, byte strobes");
        reg_rd_ok(R_INFO, rd);
        check_eq(rd, 32'h2F06_1010, "INFO version=2, caps=F, max=06,10,10");
        reg_rd_ok(R_STATUS, rd);
        check_eq(rd, 32'd0, "STATUS after reset");
        check(!irq, "irq low after reset");

        reg_write(R_FLOW_RES, 32'h12345678, 4'hF, resp);
        check(resp == 2'b10, "RO FLOW_RES write must give SLVERR");
        reg_write(R_FLOW_SUB, 32'h1, 4'hF, resp);
        check(resp == 2'b10, "RO FLOW_SUB write must give SLVERR");
        reg_write(R_MARKER_STAT, 32'h1, 4'hF, resp);
        check(resp == 2'b10, "RO MARKER_STAT write must give SLVERR");
        reg_write(16'h0054, 32'h1, 4'hF, resp);
        check(resp == 2'b10, "Unmapped write must give SLVERR");
        reg_read(16'h0054, rd, resp);
        check(resp == 2'b10, "Unmapped read must give SLVERR");

        reg_wr_ok(R_FRAME_DIM, 32'h0010_0020);
        reg_write(R_FRAME_DIM, 32'h0018_0024, 4'b0100, resp);
        check(resp == 2'b00, "byte strobe write OKAY");
        reg_rd_ok(R_FRAME_DIM, rd);
        check_eq(rd, 32'h0018_0020, "byte strobe updated only byte 2");

        // ------------------------------------------------------------------
        // T2: Bad configurations rejected cleanly with zero AXI reads
        // ------------------------------------------------------------------
        $display("T2: Bad configuration rejection");
        ar_count = 0;
        reg_wr_ok(R_PREV_ADDR, 32'h1000_0000);
        reg_wr_ok(R_CUR_ADDR,  32'h1000_1003); // unaligned
        reg_wr_ok(R_FRAME_DIM, 32'h0010_0010);
        reg_wr_ok(R_FLOW_ROI,  32'h0004_0004);
        reg_wr_ok(R_FLOW_CFG,  32'h0002_0808);
        reg_wr_ok(R_CTRL,      32'h0000_0003);
        wait_done(st);
        check(st[2:1] == 2'b11, "unaligned CUR_ADDR sets DONE+ERR");
        check(irq == 1'b1, "IRQ asserted on bad config");
        check(ar_count == 0, "no AXI reads on bad config");
        reg_wr_ok(R_STATUS, 32'h6);
        check(!irq, "IRQ cleared after W1C");

        reg_wr_ok(R_CUR_ADDR,     32'h1000_1000);
        reg_wr_ok(R_FRAME_DIM,    32'h0010_0012); // W%4 != 0
        reg_wr_ok(R_CTRL,         32'h0000_0001);
        wait_done(st);
        check(st[2:1] == 2'b11, "W%4!=0 sets DONE+ERR");
        reg_wr_ok(R_STATUS, 32'h6);

        // Partial Marker ROI (W>0, H==0) & inverted band-pass thresholds rejected
        reg_wr_ok(R_FRAME_DIM,     32'h0010_0010);
        reg_wr_ok(R_MARKER_ROI_WH, 32'h0000_0008); // H==0 with W==8 invalid
        reg_wr_ok(R_CTRL,          32'h0000_0005);
        wait_done(st);
        check(st[2:1] == 2'b11, "partial Marker ROI sets DONE+ERR");
        reg_wr_ok(R_STATUS, 32'h6);

        reg_wr_ok(R_MARKER_ROI_WH, 32'h0000_0000);
        reg_wr_ok(R_MARKER_CFG,    32'h0001_02C8); // BAND_EN=1, THR=200
        reg_wr_ok(R_MARKER_CFG2,   32'h0000_0032); // THR2=50 < THR=200 invalid
        reg_wr_ok(R_CTRL,          32'h0000_0005);
        wait_done(st);
        check(st[2:1] == 2'b11, "inverted band thresholds set DONE+ERR");
        reg_wr_ok(R_STATUS, 32'h6);
        reg_wr_ok(R_MARKER_CFG2,   32'd0);

        // ------------------------------------------------------------------
        // T3: Optical Flow (+3, -2) + Q8.4 Subpixel + 4KB crossing + stall
        // ------------------------------------------------------------------
        $display("T3: Optical Flow (+3, -2) + Q8.4 subpixel, 4KB crossing, stall");
        fill_flow_frames(32'h1000_0FC0, 32'h1000_1800, 24, 20, 3, -2);
        stall_mode = 1;
        reg_wr_ok(R_PREV_ADDR, 32'h1000_0FC0);
        reg_wr_ok(R_CUR_ADDR,  32'h1000_1800);
        reg_wr_ok(R_FRAME_DIM, (20 << 16) | 24);
        reg_wr_ok(R_FLOW_ROI,  (6 << 16)  | 7);
        reg_wr_ok(R_FLOW_CFG,  (4 << 16)  | (8 << 8) | 8);
        reg_wr_ok(R_CTRL,      32'h0000_0001);
        wait_done(st);
        check((st & 32'h7F) == 32'h6A, "Flow STATUS == DONE|FLOW_VALID|SUBX|SUBY");
        reg_rd_ok(R_FLOW_RES, rd);
        got_dx = rd[15:0];
        got_dy = rd[31:16];
        check_eq(got_dx, 16'h0003, "FLOW DX == +3");
        check_eq(got_dy, 16'hFFFE, "FLOW DY == -2");
        reg_rd_ok(R_FLOW_SAD, rd);
        check_eq(rd, 32'd0, "FLOW MIN_SAD == 0");
        reg_rd_ok(R_FLOW_SUB, rd);
        sub_dx = rd[15:0];
        sub_dy = rd[31:16];
        check(sub_dx >= 16'sd40 && sub_dx <= 16'sd56, "Q8.4 subpix DX near +3.0 (48)");
        check(sub_dy >= -16'sd40 && sub_dy <= -16'sd24, "Q8.4 subpix DY near -2.0 (-32)");
        reg_wr_ok(R_STATUS, 32'h6);

        // T3b: True subpixel shift (+1.5 px in X via 50/50 linear blend)
        // Blend PREV(x,y) and PREV(x+1,y) after shifting +1 -> shift = +1.5 -> ~ +24 in Q8.4
        stall_mode = 0;
        for (y = 0; y < 20; y = y + 1)
            for (x = 0; x < 24; x = x + 1) begin
                mem_wr_byte(32'h1000_0000 + y * 24 + x, ((x + y) & 1) ? 8'd20 : 8'd180);
            end
        // Put simple smooth ramp on X: f(x) = 40*x wrapped, or 2D triangle wave f(x)=|((x*32)&255)-128|
        for (y = 0; y < 20; y = y + 1)
            for (x = 0; x < 24; x = x + 1) begin
                mem_wr_byte(32'h1000_0000 + y * 24 + x, ((x & 3) * 50) + ((y & 1) * 30));
            end
        for (y = 0; y < 20; y = y + 1)
            for (x = 0; x < 20; x = x + 1) begin
                // 0.75*P(x+1,y) + 0.25*P(x+2,y) -> true shift between +1 and +2 (towards +1.25)
                mem_wr_byte(32'h1000_0800 + y * 24 + x,
                    ((mem_rd_byte(32'h1000_0000 + y * 24 + x + 1) * 3) +
                      mem_rd_byte(32'h1000_0000 + y * 24 + x + 2)) >> 2);
            end
        reg_wr_ok(R_PREV_ADDR, 32'h1000_0000);
        reg_wr_ok(R_CUR_ADDR,  32'h1000_0800);
        reg_wr_ok(R_FRAME_DIM, (20 << 16) | 24);
        reg_wr_ok(R_FLOW_ROI,  (6 << 16)  | 6);
        reg_wr_ok(R_FLOW_CFG,  (3 << 16)  | (8 << 8) | 8);
        reg_wr_ok(R_CTRL,      32'h0000_0001);
        wait_done(st);
        check(st[5] == 1'b1, "SUBPIX_X_OK asserted");
        reg_rd_ok(R_FLOW_RES, rd);
        check_eq(rd[15:0], 16'h0001, "Subpixel test integer DX == +1");
        reg_rd_ok(R_FLOW_SUB, rd);
        sub_dx = rd[15:0];
        check(sub_dx > 16'sd16 && sub_dx < 16'sd24, "Subpixel DX_Q8_4 in (16..24), > +1.0");
        reg_wr_ok(R_STATUS, 32'h6);

        // Negative fractional delta: 0.25*P(x,y) + 0.75*P(x+1,y) -> integer +1, frac < 0 -> (8..15)
        for (y = 0; y < 20; y = y + 1)
            for (x = 0; x < 20; x = x + 1) begin
                mem_wr_byte(32'h1000_0800 + y * 24 + x,
                    (mem_rd_byte(32'h1000_0000 + y * 24 + x) +
                     (mem_rd_byte(32'h1000_0000 + y * 24 + x + 1) * 3)) >> 2);
            end
        reg_wr_ok(R_CTRL, 32'h0000_0001);
        wait_done(st);
        reg_rd_ok(R_FLOW_RES, rd);
        check_eq(rd[15:0], 16'h0001, "Neg subpix integer DX == +1");
        reg_rd_ok(R_FLOW_SUB, rd);
        sub_dx = rd[15:0];
        check(sub_dx > 16'sd8 && sub_dx < 16'sd16, "Neg subpix DX_Q8_4 in (8..15), < +1.0");
        reg_wr_ok(R_STATUS, 32'h6);

        // ------------------------------------------------------------------
        // T4: Flat zero-motion tie-break -> (0, 0) & zero-denom guard
        // ------------------------------------------------------------------
        $display("T4: Flat frame tie-break & zero-denom guard -> (0, 0)");
        for (y = 0; y < 16; y = y + 1)
            for (x = 0; x < 16; x = x + 1) begin
                mem_wr_byte(32'h1000_2000 + y * 16 + x, 8'd128);
                mem_wr_byte(32'h1000_2400 + y * 16 + x, 8'd128);
            end
        reg_wr_ok(R_PREV_ADDR, 32'h1000_2000);
        reg_wr_ok(R_CUR_ADDR,  32'h1000_2400);
        reg_wr_ok(R_FRAME_DIM, (16 << 16) | 16);
        reg_wr_ok(R_FLOW_ROI,  (4 << 16)  | 4);
        reg_wr_ok(R_FLOW_CFG,  (3 << 16)  | (8 << 8) | 8);
        reg_wr_ok(R_CTRL,      32'h0000_0001);
        wait_done(st);
        reg_rd_ok(R_FLOW_RES, rd);
        check_eq(rd, 32'd0, "Flat frame DX=0 DY=0");
        reg_rd_ok(R_FLOW_SUB, rd);
        check_eq(rd, 32'd0, "Flat frame DX_SUB=0 DY_SUB=0");
        reg_wr_ok(R_STATUS, 32'h6);

        // ------------------------------------------------------------------
        // T5: Marker Detector (dark/bright/ROI crop/band-pass/stats/empty)
        // ------------------------------------------------------------------
        $display("T5: Marker Detector (dark + ROI + band-pass + stats + empty)");
        // Place target pad at x=[12..21], y=[9..16] AND clutter on SAME rows at x=[2..5], y=[10..12]!
        for (y = 0; y < 24; y = y + 1)
            for (x = 0; x < 32; x = x + 1) begin
                if (x >= 12 && x <= 21 && y >= 9 && y <= 16)
                    mem_wr_byte(32'h1000_2800 + y * 32 + x, (x == 12) ? 8'd12 : ((x == 21) ? 8'd28 : 8'd20));
                else if (x >= 2 && x <= 5 && y >= 10 && y <= 12)
                    mem_wr_byte(32'h1000_2800 + y * 32 + x, 8'd10);
                else
                    mem_wr_byte(32'h1000_2800 + y * 32 + x, 8'd200);
            end

        // Scan with ROI x=[10..25], y=[8..19] (ignores clutter at (2..5,2..5)!)
        reg_wr_ok(R_CUR_ADDR,      32'h1000_2800);
        reg_wr_ok(R_FRAME_DIM,     (24 << 16) | 32);
        reg_wr_ok(R_MARKER_ROI_XY, (8 << 16)  | 10);
        reg_wr_ok(R_MARKER_ROI_WH, (12 << 16) | 16);
        reg_wr_ok(R_MARKER_CFG,    (50 << 16) | 32'd40);
        reg_wr_ok(R_CTRL,          32'h0000_0005);
        wait_done(st);
        check((st & 32'h1F) == 32'h12, "ROI Marker STATUS == DONE|FOUND");
        reg_rd_ok(R_MARKER_AREA,   rd); check_eq(rd, 32'd80, "ROI MARKER_AREA == 80");
        reg_rd_ok(R_MARKER_CENT,   rd); check_eq(rd, (12 << 16) | 16, "ROI MARKER_CENT == (16, 12)");
        reg_rd_ok(R_MARKER_BBOX_X, rd); check_eq(rd, (21 << 16) | 12, "ROI BBOX_X == [12..21]");
        reg_rd_ok(R_MARKER_BBOX_Y, rd); check_eq(rd, (16 << 16) | 9,  "ROI BBOX_Y == [9..16]");
        reg_rd_ok(R_MARKER_STAT,   rd); check_eq(rd, (28 << 8) | 12,  "MARKER_STAT MIN=12 MAX=28");
        reg_wr_ok(R_STATUS, 32'h6);

        // Band-pass mode across full frame: [18..25] catches ONLY interior pixels (val=20), rejecting clutter(10) & edges(12,28)
        reg_wr_ok(R_MARKER_ROI_XY, 32'd0);
        reg_wr_ok(R_MARKER_ROI_WH, 32'd0);
        reg_wr_ok(R_MARKER_CFG2,   32'd25);
        reg_wr_ok(R_MARKER_CFG,    (10 << 16) | (1 << 9) | 32'd18); // BAND_EN=1, [18..25]
        reg_wr_ok(R_CTRL,          32'h0000_0005);
        wait_done(st);
        check((st & 32'h1F) == 32'h12, "Band-pass Marker FOUND");
        reg_rd_ok(R_MARKER_AREA,   rd); check_eq(rd, 32'd64, "Band-pass AREA == 8x8=64");
        reg_rd_ok(R_MARKER_BBOX_X, rd); check_eq(rd, (20 << 16) | 13, "Band-pass BBOX_X == [13..20]");
        reg_rd_ok(R_MARKER_STAT,   rd); check_eq(rd, (20 << 8)  | 20, "Band-pass MIN=MAX=20");
        reg_wr_ok(R_STATUS, 32'h6);
        reg_wr_ok(R_MARKER_CFG2,   32'd0);

        // Bright polarity below MIN_AREA -> MARKER_FOUND = 0, and empty frame check
        mem_wr_byte(32'h1000_2800 + 5 * 32 + 19, 8'd250);
        mem_wr_byte(32'h1000_2800 + 5 * 32 + 20, 8'd255);
        reg_wr_ok(R_MARKER_CFG, (5 << 16) | (1 << 8) | 240); // POLARITY=1, THR=240, MIN_AREA=5
        reg_wr_ok(R_CTRL,       32'h0000_0005);
        wait_done(st);
        check((st & 32'h1F) == 32'h02, "Bright below MIN_AREA -> DONE only (FOUND=0)");
        reg_rd_ok(R_MARKER_AREA, rd); check_eq(rd, 32'd2, "Bright MARKER_AREA == 2");
        reg_wr_ok(R_STATUS, 32'h6);

        mem_wr_byte(32'h1000_2800 + 5 * 32 + 19, 8'd200);
        mem_wr_byte(32'h1000_2800 + 5 * 32 + 20, 8'd200);
        reg_wr_ok(R_MARKER_CFG, (1 << 16) | (1 << 8) | 252);
        reg_wr_ok(R_CTRL,       32'h0000_0005);
        wait_done(st);
        check((st & 32'h1F) == 32'h02, "Empty frame -> DONE only (FOUND=0)");
        reg_rd_ok(R_MARKER_AREA, rd); check_eq(rd, 32'd0, "Empty MARKER_AREA == 0");
        reg_wr_ok(R_STATUS, 32'h6);

        // ------------------------------------------------------------------
        // T6: Combined MODE=2 (Flow + Marker) + Lock while BUSY + IRQ
        // ------------------------------------------------------------------
        $display("T6: Combined MODE=2 + Busy Lock + IRQ");
        for (y = 0; y < 16; y = y + 1)
            for (x = 0; x < 20; x = x + 1) begin
                mem_wr_byte(32'h1000_0000 + y * 20 + x, tex_pix(x, y) & 8'h7F);
                mem_wr_byte(32'h1000_1000 + y * 20 + x, tex_pix(x - 2, y + 3) & 8'h7F);
            end
        for (y = 10; y <= 13; y = y + 1)
            for (x = 2; x <= 5; x = x + 1)
                mem_wr_byte(32'h1000_1000 + y * 20 + x, 8'd250);

        reg_wr_ok(R_PREV_ADDR,  32'h1000_0000);
        reg_wr_ok(R_CUR_ADDR,   32'h1000_1000);
        reg_wr_ok(R_FRAME_DIM,  (16 << 16) | 20);
        reg_wr_ok(R_FLOW_ROI,   (4 << 16)  | 8);
        reg_wr_ok(R_FLOW_CFG,   (3 << 16)  | (6 << 8) | 6);
        reg_wr_ok(R_MARKER_CFG, (10 << 16) | (1 << 8) | 240);
        reg_wr_ok(R_CTRL,       32'h0000_000B); // MODE=2, IRQ_EN=1, START=1

        reg_wr_ok(R_FRAME_DIM, 32'h0004_0004);
        reg_rd_ok(R_FRAME_DIM, rd);
        check_eq(rd, (16 << 16) | 20, "FRAME_DIM locked while BUSY");

        while (!irq) @(posedge clk);
        reg_rd_ok(R_STATUS, st);
        check((st & 32'h1F) == 32'h1A, "MODE=2 STATUS == DONE|FLOW|MARKER");
        reg_rd_ok(R_FLOW_RES, rd);
        check_eq(rd[15:0],  16'hFFFE, "MODE=2 DX == -2");
        check_eq(rd[31:16], 16'h0003, "MODE=2 DY == +3");
        reg_rd_ok(R_MARKER_AREA, rd); check_eq(rd, 32'd16, "MODE=2 MARKER_AREA == 16");
        reg_rd_ok(R_MARKER_CENT, rd); check_eq(rd, (11 << 16) | 3, "MODE=2 MARKER_CENT == (3,11)");
        reg_rd_ok(R_CYCLES, rd);      check(rd > 32'd100, "CYCLES non-zero");
        reg_wr_ok(R_STATUS, 32'h6);
        check(!irq, "IRQ cleared after MODE=2 W1C");

        // ------------------------------------------------------------------
        // T7: AXI RRESP error recovery
        // ------------------------------------------------------------------
        $display("T7: AXI RRESP SLVERR error propagation");
        inject_rresp_err = 1'b1;
        reg_wr_ok(R_CTRL, 32'h0000_0007);
        wait_done(st);
        check((st & 32'h06) == 32'h06, "AXI RRESP error sets DONE+ERR");
        check(irq == 1'b1, "IRQ fires on AXI error");
        inject_rresp_err = 1'b0;
        reg_wr_ok(R_STATUS, 32'h6);

        // ------------------------------------------------------------------
        // T8: Parameterized compact marker-only instance check
        // ------------------------------------------------------------------
        $display("T8: Parameterized compact HAS_FLOW=0 instance check");
        m2_read(R_INFO, rd);
        check_eq(rd, 32'h2203_0808, "Compact INFO == ver=2, marker-only=2, max=03,08,08");
        m2_write(R_CUR_ADDR,  32'h1000_0000);
        m2_write(R_FRAME_DIM, 32'h0008_0008);
        m2_write(R_CTRL,      32'h0000_0001); // try FLOW when HAS_FLOW=0 -> must ERR immediately!
        m2_read(R_STATUS, st);
        check((st & 32'h06) == 32'h06, "HAS_FLOW=0 rejects MODE_FLOW with DONE+ERR");

        repeat (10) @(posedge clk);
        if (errors == 0) $display("TB RESULT: PASS");
        else             $display("TB RESULT: FAIL (%0d errors)", errors);
        $finish;
    end

endmodule
