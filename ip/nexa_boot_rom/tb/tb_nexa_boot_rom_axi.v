//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_boot_rom_axi.v
//  Module      : tb_nexa_boot_rom_axi
//  Description : Self-checking testbench for nexa_boot_rom (AXI4 slave, read-only
//                ROM with out-of-range SLVERR). AXI4 master BFM, reference image
//                loaded from the same hex file as the DUT, protocol monitor.
//  Clock/Reset : 100 MHz clock, active-low rst_n
//  Version     : 1.0
//  Notes       : - Run from ip/nexa_boot_rom/sim so ROM_FILE resolves.
//                - ROM_FILE defaults to tb/rom_pattern.hex (1024 unique words),
//                  which catches address-decode mistakes. ROM_AB = 10 -> 4 KB
//                  physical ROM; WIN_BITS = 13 -> 8 KB decoded window, so
//                  addresses 4 KB .. 8 KB are "in the window, beyond the ROM".
//                - Tests: T1 full image single reads, T2 bursts (1..256 beats),
//                  T3 random bursts with read back-pressure, T4 out of range
//                  (single and bursts that run past the end), T5 writes ->
//                  SLVERR and ROM unchanged, T6 ID echo + final full re-read.
//                - Prints "TB RESULT: PASS" or "TB RESULT: FAIL".
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_boot_rom_axi;

    parameter ROM_FILE = "../tb/rom_pattern.hex";
    parameter ROM_AB   = 10;
    parameter WIN_BITS = 13;
    parameter TIMEOUT_CYCLES = 3000000;

    localparam ID_W       = 4;
    localparam DEPTH      = 1 << ROM_AB;
    localparam PHYS_BYTES = DEPTH * 4;
    localparam WIN_BYTES  = 1 << WIN_BITS;

    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    // ---------------- DUT connections ----------------
    reg  [ID_W-1:0] awid;   reg [31:0] awaddr; reg [7:0] awlen; reg [2:0] awsize;
    reg             awvalid; wire awready;
    reg  [31:0]     wdata;  reg [3:0]  wstrb;  reg wlast, wvalid; wire wready;
    wire [ID_W-1:0] bid;    wire [1:0] bresp;  wire bvalid; reg bready;
    reg  [ID_W-1:0] arid;   reg [31:0] araddr; reg [7:0] arlen; reg [2:0] arsize;
    reg             arvalid; wire arready;
    wire [ID_W-1:0] rid;    wire [31:0] rdata; wire [1:0] rresp; wire rlast, rvalid;
    reg             rready;

    nexa_boot_rom #(
        .ADDR_W(32), .DATA_W(32), .ID_W(ID_W),
        .ROM_ADDR_BITS(ROM_AB), .WINDOW_BITS(WIN_BITS), .INIT_FILE(ROM_FILE)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .s_awid(awid), .s_awaddr(awaddr), .s_awlen(awlen), .s_awsize(awsize),
        .s_awvalid(awvalid), .s_awready(awready),
        .s_wdata(wdata), .s_wstrb(wstrb), .s_wlast(wlast),
        .s_wvalid(wvalid), .s_wready(wready),
        .s_bid(bid), .s_bresp(bresp), .s_bvalid(bvalid), .s_bready(bready),
        .s_arid(arid), .s_araddr(araddr), .s_arlen(arlen), .s_arsize(arsize),
        .s_arvalid(arvalid), .s_arready(arready),
        .s_rid(rid), .s_rdata(rdata), .s_rresp(rresp), .s_rlast(rlast),
        .s_rvalid(rvalid), .s_rready(rready)
    );

    // ---------------- reference image ----------------
    reg [31:0] rom_ref [0:DEPTH-1];
    initial $readmemh(ROM_FILE, rom_ref);

    function [31:0] exp_data;
        input [31:0] a;
        begin
            exp_data = (a < PHYS_BYTES) ? rom_ref[a[ROM_AB+1:2]] : 32'd0;
        end
    endfunction

    function [1:0] exp_resp;
        input [31:0] a;
        begin
            exp_resp = (a < PHYS_BYTES) ? 2'b00 : 2'b10;
        end
    endfunction

    // ---------------- error bookkeeping ----------------
    integer errors = 0;
    integer seed   = 32'h1234ABCD;

    task check(input cond, input [8*44:1] msg);
        begin
            if (!cond) begin
                errors = errors + 1;
                if (errors <= 20) $display("[%0t] CHECK FAILED: %0s", $time, msg);
            end
        end
    endtask

    // ---------------- handshake monitors (sample values just before the edge) ----------------
    reg                ar_hs, aw_hs, w_hs, r_hs, b_hs;
    reg [31:0]         r_data_m;  reg [1:0] r_resp_m;  reg r_last_m;  reg [ID_W-1:0] r_id_m;
    reg [1:0]          b_resp_m;  reg [ID_W-1:0] b_id_m;

    always @(posedge clk) begin
        ar_hs    <= arvalid & arready;
        aw_hs    <= awvalid & awready;
        w_hs     <= wvalid  & wready;
        r_hs     <= rvalid  & rready;
        b_hs     <= bvalid  & bready;
        r_data_m <= rdata;  r_resp_m <= rresp;  r_last_m <= rlast;  r_id_m <= rid;
        b_resp_m <= bresp;  b_id_m   <= bid;
    end

    // R channel must hold its value while rvalid & !rready
    reg                stall_q;
    reg [31:0]         st_data;  reg [1:0] st_resp;  reg st_last;  reg [ID_W-1:0] st_id;
    always @(posedge clk) begin
        if (rst_n && stall_q) begin
            if (!rvalid)                                    check(1'b0, "R: rvalid dropped while stalled");
            else if (rdata !== st_data || rresp !== st_resp ||
                     rlast !== st_last || rid   !== st_id)  check(1'b0, "R: payload changed while stalled");
        end
        stall_q <= rvalid & ~rready;
        st_data <= rdata;  st_resp <= rresp;  st_last <= rlast;  st_id <= rid;
    end

    // ---------------- master BFM ----------------
    integer            stall_pct;                  // 0..127, chance per cycle that rready = 0
    reg [31:0]         rd_data [0:255];
    reg [1:0]          rd_resp [0:255];
    reg                rd_last [0:255];
    reg [ID_W-1:0]     rd_id   [0:255];
    integer            rd_n;

    task axi_read(input [ID_W-1:0] id, input [31:0] addr, input [7:0] len);
        integer guard;
        begin
            @(posedge clk); #1;
            arvalid = 1'b1; arid = id; araddr = addr; arlen = len; arsize = 3'd2;
            @(posedge clk); #1;
            guard = 0;
            while (!ar_hs && guard < 1000) begin @(posedge clk); #1; guard = guard + 1; end
            check(ar_hs, "AR: not accepted (timeout)");
            arvalid = 1'b0;

            rd_n = 0; guard = 0;
            while (rd_n <= len && guard < 100000) begin
                rready = (stall_pct == 0) ? 1'b1
                       : ((($random(seed) & 32'h7FFFFFFF) % 128) >= stall_pct);
                @(posedge clk); #1;
                if (r_hs) begin
                    rd_data[rd_n] = r_data_m;  rd_resp[rd_n] = r_resp_m;
                    rd_last[rd_n] = r_last_m;  rd_id[rd_n]   = r_id_m;
                    rd_n = rd_n + 1;
                end
                guard = guard + 1;
            end
            rready = 1'b0;
            check(rd_n == len + 1, "R: beats missing (timeout)");
        end
    endtask

    task read_check(input [ID_W-1:0] id, input [31:0] addr, input [7:0] len);
        integer i;
        reg [31:0] a;
        begin
            axi_read(id, addr, len);
            for (i = 0; i <= len && i < rd_n; i = i + 1) begin
                a = addr + 4 * i;
                if (rd_data[i] !== exp_data(a)) begin
                    errors = errors + 1;
                    if (errors <= 20) $display("[%0t] DATA  addr %08x beat %0d: got %08x exp %08x",
                                               $time, a, i, rd_data[i], exp_data(a));
                end
                if (rd_resp[i] !== exp_resp(a)) begin
                    errors = errors + 1;
                    if (errors <= 20) $display("[%0t] RRESP addr %08x beat %0d: got %b exp %b",
                                               $time, a, i, rd_resp[i], exp_resp(a));
                end
                if (rd_id[i] !== id) begin
                    errors = errors + 1;
                    if (errors <= 20) $display("[%0t] RID   addr %08x beat %0d: got %h exp %h",
                                               $time, a, i, rd_id[i], id);
                end
                if (rd_last[i] !== (i == len)) begin
                    errors = errors + 1;
                    if (errors <= 20) $display("[%0t] RLAST addr %08x beat %0d wrong", $time, a, i);
                end
            end
        end
    endtask

    reg [1:0]          wr_resp;
    reg [ID_W-1:0]     wr_id;

    task axi_write(input [ID_W-1:0] id, input [31:0] addr, input [7:0] len, input [31:0] base);
        integer i, guard;
        begin
            @(posedge clk); #1;
            awvalid = 1'b1; awid = id; awaddr = addr; awlen = len; awsize = 3'd2;
            bready  = 1'b1;
            @(posedge clk); #1;
            guard = 0;
            while (!aw_hs && guard < 1000) begin @(posedge clk); #1; guard = guard + 1; end
            check(aw_hs, "AW: not accepted (timeout)");
            awvalid = 1'b0;

            for (i = 0; i <= len; i = i + 1) begin
                wvalid = 1'b1; wdata = base + i; wstrb = 4'hF; wlast = (i == len);
                @(posedge clk); #1;
                guard = 0;
                while (!w_hs && guard < 1000) begin @(posedge clk); #1; guard = guard + 1; end
                check(w_hs, "W: beat not accepted (timeout)");
            end
            wvalid = 1'b0; wlast = 1'b0;

            guard = 0;
            while (!b_hs && guard < 1000) begin @(posedge clk); #1; guard = guard + 1; end
            check(b_hs, "B: no write response (timeout)");
            wr_resp = b_resp_m;  wr_id = b_id_m;
            bready  = 1'b0;
        end
    endtask

    // ---------------- sequence ----------------
    integer i, k;
    reg [31:0] a32;
    reg [7:0]  l8;

    initial begin
        awid = 0; awaddr = 0; awlen = 0; awsize = 3'd2; awvalid = 0;
        wdata = 0; wstrb = 0; wlast = 0; wvalid = 0; bready = 0;
        arid = 0; araddr = 0; arlen = 0; arsize = 3'd2; arvalid = 0; rready = 0;
        stall_pct = 0;

        $display("=== tb_nexa_boot_rom_axi  DEPTH=%0d words  window=%0d bytes  ROM_FILE=%0s ===",
                 DEPTH, WIN_BYTES, ROM_FILE);

        repeat (5) @(posedge clk);
        #1 rst_n = 1'b1;
        repeat (3) @(posedge clk);

        $display("T1  full image, single-beat reads");
        for (i = 0; i < DEPTH; i = i + 1) read_check(i[3:0], i * 4, 8'd0);

        $display("T2  bursts of 2, 4, 8, 16 and 256 beats");
        read_check(4'h3, 32'h0000, 8'd1);
        read_check(4'h9, 32'h0100, 8'd3);
        read_check(4'hF, 32'h07F0, 8'd7);
        read_check(4'h1, 32'h0404, 8'd15);
        read_check(4'h5, 32'h0000, 8'd255);

        $display("T3  random bursts with read back-pressure");
        stall_pct = 64;
        for (k = 0; k < 60; k = k + 1) begin
            l8  = ($random(seed) & 32'h7FFFFFFF) % 16;
            a32 = ((($random(seed) & 32'h7FFFFFFF) % (DEPTH - 16)) * 4);
            read_check(k[3:0], a32, l8);
        end
        stall_pct = 0;

        $display("T4  out of range: inside the window but beyond the ROM -> SLVERR");
        read_check(4'h2, PHYS_BYTES - 4,        8'd0);     // last real word: OKAY
        read_check(4'h2, PHYS_BYTES,            8'd0);     // first word past the end
        read_check(4'h2, PHYS_BYTES + 4,        8'd0);
        read_check(4'h2, WIN_BYTES - 4,         8'd0);     // last word of the window
        read_check(4'h4, PHYS_BYTES - 32,       8'd15);    // 8 good beats, then 8 errors
        read_check(4'h4, PHYS_BYTES - 4,        8'd3);     // 1 good beat, then 3 errors

        $display("T5  writes are rejected with SLVERR and the ROM stays unchanged");
        axi_write(4'h6, 32'h0010,          8'd0, 32'hDEAD0000);
        check(wr_resp === 2'b10, "T5 single write: bresp not SLVERR");
        check(wr_id   === 4'h6,  "T5 single write: bid mismatch");
        axi_write(4'h7, 32'h0020,          8'd3, 32'hBEEF0000);
        check(wr_resp === 2'b10, "T5 burst write: bresp not SLVERR");
        check(wr_id   === 4'h7,  "T5 burst write: bid mismatch");
        axi_write(4'h8, PHYS_BYTES,        8'd0, 32'h0BADADD0);
        check(wr_resp === 2'b10, "T5 out-of-range write: bresp not SLVERR");
        axi_write(4'hA, PHYS_BYTES - 8,    8'd3, 32'hC0FFEE00);
        check(wr_resp === 2'b10, "T5 write across the end: bresp not SLVERR");
        read_check(4'h1, 32'h0010,         8'd0);
        read_check(4'h1, 32'h0020,         8'd3);
        read_check(4'h1, PHYS_BYTES - 8,   8'd1);

        $display("T6  final full re-read in 16-beat bursts with back-pressure");
        stall_pct = 32;
        for (i = 0; i < DEPTH / 16; i = i + 1) read_check(i[3:0], i * 64, 8'd15);
        stall_pct = 0;

        repeat (10) @(posedge clk);
        if (errors == 0) $display("TB RESULT: PASS");
        else             $display("TB RESULT: FAIL (%0d errors)", errors);
        $finish;
    end

    initial begin
        repeat (TIMEOUT_CYCLES) @(posedge clk);
        $display("TB RESULT: FAIL (timeout)");
        $finish;
    end

endmodule
