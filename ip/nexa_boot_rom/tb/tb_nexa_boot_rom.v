//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_boot_rom.v
//  Module      : tb_nexa_boot_rom
//  Description : Self-checking testbench for nexa_boot_rom (AXI4-Lite slave,
//                read-only, 1-cycle read latency, writes answered SLVERR).
//                AXI4-Lite master BFM + reference image loaded from the same
//                hex file as the DUT + protocol monitors.
//  Clock/Reset : 100 MHz clock, active-low resetn
//  Version     : 1.0
//  Notes       : - Run from the ip/nexa_boot_rom/sim folder so ROM_FILE resolves.
//                - ROM_FILE defaults to tb/rom_pattern.hex (1024 unique words),
//                  which catches address-decode mistakes. To test the real
//                  firmware use  -gROM_FILE="<path>/boot.hex"  (words missing
//                  from the file are X in both DUT and reference; the
//                  comparison uses !== so X matches X).
//                - Tests: R1 full image read, R2 read back-pressure, R3 random
//                  reads, R4 out-of-range -> SLVERR, R5 unaligned byte address,
//                  R6 writes -> SLVERR (AW/W ordering, delayed/early bready),
//                  R7 concurrent read + write, R8 reset in the middle of a
//                  transaction, R9 final full image re-read (ROM unchanged).
//                - Prints "TB RESULT: PASS" or "TB RESULT: FAIL".
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_boot_rom;

    parameter ROM_FILE       = "../tb/rom_pattern.hex";
    parameter DEPTH_WORDS    = 1024;                 // 4 KB, power of 2
    parameter TIMEOUT_CYCLES = 400000;
    parameter NUM_RANDOM     = 500;

    localparam IDX_W = $clog2(DEPTH_WORDS);

    // ---------------------------------------------------------------- clock/reset
    reg clk    = 1'b0;
    reg resetn = 1'b0;
    always #5 clk = ~clk;

    // ---------------------------------------------------------------- AXI4-Lite signals
    reg  [31:0] awaddr;  reg awvalid;  wire awready;
    reg  [31:0] wdata;   reg [3:0] wstrb; reg wvalid; wire wready;
    wire [1:0]  bresp;   wire bvalid;  reg bready;
    reg  [31:0] araddr;  reg arvalid;  wire arready;
    wire [31:0] rdata;   wire [1:0] rresp; wire rvalid; reg rready;

    nexa_boot_rom_axil #(
        .ADDR_W     (32),
        .DEPTH_WORDS(DEPTH_WORDS),
        .INIT_FILE  (ROM_FILE)
    ) dut (
        .clk(clk), .resetn(resetn),
        .s_axil_awaddr(awaddr), .s_axil_awvalid(awvalid), .s_axil_awready(awready),
        .s_axil_wdata(wdata), .s_axil_wstrb(wstrb), .s_axil_wvalid(wvalid),
        .s_axil_wready(wready),
        .s_axil_bresp(bresp), .s_axil_bvalid(bvalid), .s_axil_bready(bready),
        .s_axil_araddr(araddr), .s_axil_arvalid(arvalid), .s_axil_arready(arready),
        .s_axil_rdata(rdata), .s_axil_rresp(rresp), .s_axil_rvalid(rvalid),
        .s_axil_rready(rready)
    );

    // ---------------------------------------------------------------- reference image
    reg [31:0] rom_ref [0:DEPTH_WORDS-1];
    initial $readmemh(ROM_FILE, rom_ref);

    function [31:0] exp_word;            // expected data for an in-range byte address
        input [31:0] a;
        begin
            exp_word = rom_ref[(a >> 2) % DEPTH_WORDS];
        end
    endfunction

    function in_win;                     // 1 = inside the ROM window
        input [31:0] a;
        begin
            in_win = ((a >> (IDX_W + 2)) == 0);
        end
    endfunction

    // ---------------------------------------------------------------- bookkeeping
    integer err_cnt = 0;
    integer rd_total = 0;
    integer wr_total = 0;

    task check;
        input         cond;
        input [255:0] msg;
        begin
            if (!cond) begin
                err_cnt = err_cnt + 1;
                $display("[%0t] ERROR: %0s", $time, msg);
            end
        end
    endtask

    task check32;
        input [31:0]  got;
        input [31:0]  exp;
        input [255:0] msg;
        begin
            if (got !== exp) begin
                err_cnt = err_cnt + 1;
                $display("[%0t] ERROR: %0s got=%08h exp=%08h", $time, msg, got, exp);
            end
        end
    endtask

    // ---------------------------------------------------------------- random source
    reg [31:0] rnd = 32'h1BAD_B002;
    task rnd_next;
        begin
            rnd = rnd ^ (rnd << 13);
            rnd = rnd ^ (rnd >> 17);
            rnd = rnd ^ (rnd << 5);
        end
    endtask

    // ---------------------------------------------------------------- knobs
    integer g_rgap;      // 1 = random rready low cycles
    integer g_bdly;      // cycles bready is held low after bvalid
    integer g_early_b;   // 1 = bready is already high before bvalid
    reg [31:0] rd_data;
    reg [1:0]  rd_resp;
    reg [1:0]  wr_resp;

    // ---------------------------------------------------------------- protocol monitors
    reg        resetn_d;
    reg        rvalid_d, rready_d, bvalid_d, bready_d, ar_hs_d;
    reg [31:0] rdata_d;
    reg [1:0]  rresp_d, bresp_d;
    integer    ar_cnt, r_cnt, aw_cnt, w_cnt, b_cnt;
    reg [3:0]  rst_cyc = 4'd0;

    always @(posedge clk) begin
        if (!resetn) begin
            ar_cnt = 0; r_cnt = 0; aw_cnt = 0; w_cnt = 0; b_cnt = 0;
            ar_hs_d <= 1'b0;
            if (rst_cyc != 4'hF) rst_cyc <= rst_cyc + 4'd1;
            // outputs must be idle once reset has been seen by the DUT
            if (rst_cyc >= 4'd2 && resetn_d === 1'b0) begin
                if (rvalid) begin err_cnt = err_cnt + 1; $display("[%0t] ERROR: rvalid during reset", $time); end
                if (bvalid) begin err_cnt = err_cnt + 1; $display("[%0t] ERROR: bvalid during reset", $time); end
            end
        end else begin
            rst_cyc <= 4'd0;
            // ---- responses must be held stable until accepted ----
            if (resetn_d && rvalid_d && !rready_d) begin
                if (!rvalid)           begin err_cnt = err_cnt + 1; $display("[%0t] ERROR: rvalid dropped before rready", $time); end
                if (rdata !== rdata_d) begin err_cnt = err_cnt + 1; $display("[%0t] ERROR: rdata changed while stalled", $time); end
                if (rresp !== rresp_d) begin err_cnt = err_cnt + 1; $display("[%0t] ERROR: rresp changed while stalled", $time); end
            end
            if (resetn_d && bvalid_d && !bready_d) begin
                if (!bvalid)           begin err_cnt = err_cnt + 1; $display("[%0t] ERROR: bvalid dropped before bready", $time); end
                if (bresp !== bresp_d) begin err_cnt = err_cnt + 1; $display("[%0t] ERROR: bresp changed while stalled", $time); end
            end
            // ---- design intent: one read outstanding, 1-cycle read latency ----
            if (rvalid && arready) begin err_cnt = err_cnt + 1; $display("[%0t] ERROR: arready high while rvalid pending", $time); end
            if (ar_hs_d && !rvalid) begin err_cnt = err_cnt + 1; $display("[%0t] ERROR: rvalid not asserted 1 cycle after AR", $time); end
            // ---- no response without a request ----
            if (rvalid && (ar_cnt - r_cnt) <= 0) begin err_cnt = err_cnt + 1; $display("[%0t] ERROR: rvalid without a read request", $time); end
            if (bvalid && (((aw_cnt - b_cnt) <= 0) || ((w_cnt - b_cnt) <= 0))) begin
                err_cnt = err_cnt + 1; $display("[%0t] ERROR: bvalid without a write request", $time);
            end
            // ---- handshake counters ----
            ar_hs_d <= (arvalid && arready);
            if (arvalid && arready)   ar_cnt = ar_cnt + 1;
            if (rvalid  && rready)    r_cnt  = r_cnt  + 1;
            if (awvalid && awready)   aw_cnt = aw_cnt + 1;
            if (wvalid  && wready)    w_cnt  = w_cnt  + 1;
            if (bvalid  && bready)    b_cnt  = b_cnt  + 1;
        end
        resetn_d <= resetn;
        rvalid_d <= rvalid; rready_d <= rready; rdata_d <= rdata; rresp_d <= rresp;
        bvalid_d <= bvalid; bready_d <= bready; bresp_d <= bresp;
    end

    // ---------------------------------------------------------------- read BFM
    // Reads one word at byte address 'addr' -> rd_data / rd_resp
    task automatic axi_read;
        input [31:0] addr;
        reg got;
        begin
            #1;
            araddr = addr; arvalid = 1'b1;
            @(posedge clk);
            while (!arready) @(posedge clk);
            #1 arvalid = 1'b0;
            got = 1'b0;
            while (!got) begin
                rnd_next;
                #1 rready = g_rgap ? rnd[4] : 1'b1;
                @(posedge clk);
                if (rvalid && rready) begin
                    rd_data = rdata;
                    rd_resp = rresp;
                    got = 1'b1;
                end
            end
            #1 rready = 1'b0;
            rd_total = rd_total + 1;
        end
    endtask

    // Read + compare with the reference (OKAY + data in window, SLVERR + 0 outside)
    task automatic read_check;
        input [31:0]  addr;
        input [255:0] msg;
        begin
            axi_read(addr);
            if (in_win(addr)) begin
                if (rd_resp !== 2'b00) begin
                    err_cnt = err_cnt + 1;
                    $display("[%0t] ERROR: %0s addr=%08h rresp=%b (exp OKAY)", $time, msg, addr, rd_resp);
                end
                if (rd_data !== exp_word(addr)) begin
                    err_cnt = err_cnt + 1;
                    $display("[%0t] ERROR: %0s addr=%08h got=%08h exp=%08h", $time, msg, addr, rd_data, exp_word(addr));
                end
            end else begin
                if (rd_resp !== 2'b10) begin
                    err_cnt = err_cnt + 1;
                    $display("[%0t] ERROR: %0s addr=%08h rresp=%b (exp SLVERR)", $time, msg, addr, rd_resp);
                end
                if (rd_data !== 32'd0) begin
                    err_cnt = err_cnt + 1;
                    $display("[%0t] ERROR: %0s addr=%08h rdata=%08h (exp 0 on error)", $time, msg, addr, rd_data);
                end
            end
        end
    endtask

    // ---------------------------------------------------------------- write BFM
    // AW is delayed by 'awd' cycles, W by 'wd' cycles. Every write must get SLVERR.
    task automatic axi_write;
        input [31:0] addr;
        input [31:0] data;
        input [3:0]  strb;
        input integer awd;
        input integer wd;
        integer k;
        begin
            if (g_early_b) begin #1 bready = 1'b1; end
            fork
                begin
                    repeat (awd) @(posedge clk);
                    #1 awaddr = addr; awvalid = 1'b1;
                    @(posedge clk);
                    while (!awready) @(posedge clk);
                    #1 awvalid = 1'b0;
                end
                begin
                    repeat (wd) @(posedge clk);
                    #1 wdata = data; wstrb = strb; wvalid = 1'b1;
                    @(posedge clk);
                    while (!wready) @(posedge clk);
                    #1 wvalid = 1'b0;
                end
            join
            // B channel
            @(posedge clk);
            while (!bvalid) @(posedge clk);
            wr_resp = bresp;
            check(bresp === 2'b10, "write bresp is not SLVERR");
            if (g_early_b) begin
                #1 bready = 1'b0;                      // accepted at the edge above
            end else begin
                for (k = 0; k < g_bdly; k = k + 1) begin
                    @(posedge clk);
                    check(bvalid === 1'b1,      "bvalid dropped before bready");
                    check(bresp  === 2'b10,     "bresp changed while stalled");
                end
                #1 bready = 1'b1;
                @(posedge clk);
                #1 bready = 1'b0;
            end
            wr_total = wr_total + 1;
        end
    endtask

    // ---------------------------------------------------------------- tests
    integer i, j, n;
    reg [31:0] a;
    reg        gotA, gotB, arB_done;
    reg [31:0] addrA, addrB;

    task test_r1_full_read;
        begin
            $display("R1  read the whole image (%0d words)", DEPTH_WORDS);
            g_rgap = 0;
            for (i = 0; i < DEPTH_WORDS; i = i + 1) read_check(i * 4, "R1");
            $display("R1b same with random rready back-pressure");
            g_rgap = 1;
            for (i = 0; i < DEPTH_WORDS; i = i + 1) read_check(i * 4, "R1b");
            g_rgap = 0;
        end
    endtask

    task test_r2_backpressure;
        begin
            $display("R2  stalled read response blocks a new AR");
            addrA = 32'h0000_0014;                      // word 5
            addrB = 32'h0000_0024;                      // word 9
            g_rgap = 0;
            // issue read A, keep rready low
            #1 araddr = addrA; arvalid = 1'b1; rready = 1'b0;
            @(posedge clk);
            while (!arready) @(posedge clk);
            #1 arvalid = 1'b0;
            repeat (3) begin
                @(posedge clk);
                check(rvalid === 1'b1, "R2 rvalid not held");
                check32(rdata, exp_word(addrA), "R2 rdata A while stalled");
                check(rresp === 2'b00, "R2 rresp A while stalled");
            end
            // present AR for B while A is still pending: must NOT be accepted
            #1 araddr = addrB; arvalid = 1'b1;
            repeat (4) begin
                @(posedge clk);
                check(arready === 1'b0, "R2 arready high while rvalid pending");
                check32(rdata, exp_word(addrA), "R2 rdata A disturbed by new AR");
            end
            // release A
            #1 rready = 1'b1;
            gotA = 1'b0; arB_done = 1'b0; gotB = 1'b0;
            while (!gotB) begin
                @(posedge clk);
                if (rvalid && rready) begin
                    if (!gotA) begin
                        gotA = 1'b1;
                        check32(rdata, exp_word(addrA), "R2 data A");
                    end else begin
                        gotB = 1'b1;
                        check32(rdata, exp_word(addrB), "R2 data B");
                    end
                end
                if (arvalid && arready) begin
                    #1 arvalid = 1'b0;
                    arB_done = 1'b1;
                end
            end
            check(arB_done === 1'b1, "R2 AR B never accepted");
            #1 rready = 1'b0;
        end
    endtask

    task test_r3_random_reads;
        begin
            $display("R3  random reads (%0d)", NUM_RANDOM);
            for (i = 0; i < NUM_RANDOM; i = i + 1) begin
                rnd_next;
                g_rgap = rnd[0];
                a = (rnd >> 8) % DEPTH_WORDS;            // word index
                a = a << 2;
                rnd_next;
                repeat (rnd[2:0]) @(posedge clk);          // idle gap between reads
                read_check(a, "R3");
            end
            g_rgap = 0;
        end
    endtask

    task test_r4_out_of_range;
        begin
            $display("R4  out-of-range reads -> SLVERR, data 0");
            read_check(DEPTH_WORDS * 4 - 4, "R4 last word");        // still inside
            read_check(DEPTH_WORDS * 4,     "R4 first word past end");
            read_check(DEPTH_WORDS * 4 + 4, "R4 past end +4");
            read_check(32'h0001_0000,       "R4 64 KB");
            read_check(32'h1000_0000,       "R4 SRAM base");
            read_check(32'h4000_0000,       "R4 APB base");
            read_check(32'h8000_0000,       "R4 DDR base");
            read_check(32'hFFFF_FFFC,       "R4 top of space");
            $display("R4b a valid read right after an error is OKAY again");
            read_check(32'h0000_0000,       "R4b word 0");
            read_check(DEPTH_WORDS * 4,     "R4b error");
            read_check(32'h0000_0040,       "R4b word 16");
        end
    endtask

    task test_r5_unaligned;
        begin
            $display("R5  byte offsets inside a word read the same word");
            for (i = 0; i < 16; i = i + 1)
                for (j = 1; j < 4; j = j + 1)
                    read_check(i * 4 + j, "R5 unaligned");
        end
    endtask

    task test_r6_writes;
        begin
            $display("R6  writes are rejected with SLVERR");
            g_bdly = 0; g_early_b = 0;
            axi_write(32'h0000_0010, 32'hDEADBEEF, 4'hF, 0, 0);     // AW and W together
            axi_write(32'h0000_0014, 32'hCAFEF00D, 4'h3, 0, 5);     // AW first, W late
            axi_write(32'h0000_0018, 32'h12345678, 4'hC, 5, 0);     // W first, AW late
            axi_write(32'h0000_001C, 32'hFFFFFFFF, 4'h0, 3, 3);     // strobe = 0
            g_bdly = 4;                                              // bready late
            axi_write(32'h0000_0020, 32'hA5A5A5A5, 4'hF, 0, 0);
            g_bdly = 0; g_early_b = 1;                               // bready already high
            axi_write(32'h0000_0024, 32'h5A5A5A5A, 4'hF, 0, 0);
            g_early_b = 0;
            axi_write(DEPTH_WORDS * 4, 32'h0BADADD0, 4'hF, 0, 0);    // out-of-range address
            axi_write(32'hFFFF_FFFC,   32'h0BADADD1, 4'hF, 0, 0);

            $display("R6b back-to-back random writes");
            for (i = 0; i < 40; i = i + 1) begin
                rnd_next; g_bdly = rnd[1:0]; g_early_b = rnd[5];
                rnd_next;
                axi_write((rnd[19:8] << 2), rnd, rnd[3:0], rnd[22:20] & 3'd3, rnd[26:24] & 3'd3);
            end
            g_bdly = 0; g_early_b = 0;
            $display("R6c ROM content unchanged after writes (spot check)");
            for (i = 0; i < 16; i = i + 1) read_check(32'h0000_0010 + i * 4, "R6c");
        end
    endtask

    task test_r7_concurrent;
        begin
            $display("R7  read and write at the same time");
            g_rgap = 1; g_bdly = 1; g_early_b = 0;
            fork
                begin : rd_thread
                    integer ii;
                    for (ii = 0; ii < 32; ii = ii + 1)
                        read_check(ii * 4, "R7 read");
                end
                begin : wr_thread
                    integer jj;
                    for (jj = 0; jj < 16; jj = jj + 1)
                        axi_write(jj * 4, 32'hC0DE0000 + jj, 4'hF, 0, 0);
                end
            join
            g_rgap = 0; g_bdly = 0;
        end
    endtask

    task test_r8_reset;
        begin
            $display("R8  reset in the middle of a transaction");
            g_rgap = 0; g_bdly = 0; g_early_b = 0;
            // leave one read response and one write response pending
            #1 araddr = 32'h0000_0008; arvalid = 1'b1; rready = 1'b0; bready = 1'b0;
            #0 awaddr = 32'h0000_0010; awvalid = 1'b1; wdata = 32'h1; wstrb = 4'hF; wvalid = 1'b1;
            @(posedge clk);
            while (!arready) @(posedge clk);
            #1 arvalid = 1'b0;
            @(posedge clk);
            while (!awready) @(posedge clk);
            #1 awvalid = 1'b0; wvalid = 1'b0;
            repeat (3) @(posedge clk);
            check(rvalid === 1'b1, "R8 rvalid should be pending before reset");
            check(bvalid === 1'b1, "R8 bvalid should be pending before reset");
            // apply reset
            #1 resetn = 1'b0;
            repeat (4) @(posedge clk);
            check(rvalid === 1'b0, "R8 rvalid not cleared by reset");
            check(bvalid === 1'b0, "R8 bvalid not cleared by reset");
            #1 resetn = 1'b1;
            repeat (2) @(posedge clk);
            // normal operation afterwards
            read_check(32'h0000_0020, "R8 read after reset");
            read_check(32'h0000_0000, "R8 read after reset 2");
            axi_write(32'h0000_0004, 32'h77, 4'hF, 0, 0);
        end
    endtask

    task test_r9_final_reread;
        begin
            $display("R9  final full re-read: ROM must be unchanged");
            g_rgap = 0;
            for (i = 0; i < DEPTH_WORDS; i = i + 1) read_check(i * 4, "R9");
        end
    endtask

    // ---------------------------------------------------------------- main
    initial begin
        awaddr = 0; awvalid = 0; wdata = 0; wstrb = 4'hF; wvalid = 0; bready = 0;
        araddr = 0; arvalid = 0; rready = 0;
        g_rgap = 0; g_bdly = 0; g_early_b = 0; rd_data = 0; rd_resp = 0; wr_resp = 0;

        repeat (5) @(posedge clk);
        #1 resetn = 1'b1;
        repeat (3) @(posedge clk);

        $display("=== tb_nexa_boot_rom  DEPTH_WORDS=%0d  ROM_FILE=%0s ===", DEPTH_WORDS, ROM_FILE);
        test_r1_full_read;
        test_r2_backpressure;
        test_r3_random_reads;
        test_r4_out_of_range;
        test_r5_unaligned;
        test_r6_writes;
        test_r7_concurrent;
        test_r8_reset;
        test_r9_final_reread;

        repeat (10) @(posedge clk);
        $display("--------------------------------------------------");
        $display(" reads=%0d  writes=%0d  errors=%0d", rd_total, wr_total, err_cnt);
        $display("--------------------------------------------------");
        if (err_cnt == 0) $display("TB RESULT: PASS");
        else              $display("TB RESULT: FAIL (%0d errors)", err_cnt);
        $finish;
    end

    // watchdog
    initial begin
        repeat (TIMEOUT_CYCLES) @(posedge clk);
        $display("TB RESULT: FAIL (timeout)");
        $finish;
    end

endmodule
