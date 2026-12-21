//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_uart1.v
//  Module      : tb_nexa_uart1
//  Description : Self-checking testbench for nexa_uart1_top (MAVLink radio).
//                Prints "TB RESULT: PASS" or "TB RESULT: FAIL".
//  DUTs        : "dut_def"  default parameters (100 MHz, 57600 baud): only the
//                           reset values of the registers are checked
//                "dut"      CLK_HZ = 6_250_000, BAUD = 57600 (scaled clock so the
//                           simulation is short, same code path): traffic tests
//  Tests       : reset values; safe reset; exact bit time with fractional divisor;
//                40-byte TX packet; CTS; RTS at 60 of 64; RX threshold interrupt
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_uart1;

    localparam integer CLK_S  = 6_250_000;
    localparam integer BAUD_S = 57600;
    localparam integer BITCLK = (CLK_S + BAUD_S / 2) / BAUD_S;   // clocks per bit

    real HALF = 500000000.0 / CLK_S;                 // ns
    real BT;                                          // bit time, ns

    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #(HALF) clk = ~clk;

    //--------------------------------------------------------------------------
    // APB master (tgt 0 = dut_def, 1 = dut)
    //--------------------------------------------------------------------------
    reg         psel = 1'b0, penable = 1'b0, pwrite = 1'b0;
    reg  [11:0] paddr  = 12'd0;
    reg  [31:0] pwdata = 32'd0;
    integer     tgt    = 0;

    wire        psel0 = psel & (tgt == 0);
    wire        psel1 = psel & (tgt == 1);
    wire [31:0] prdata0, prdata1;
    wire        pready0, pready1, pslverr0, pslverr1;
    wire [31:0] prdata  = (tgt == 0) ? prdata0  : prdata1;
    wire        pslverr = (tgt == 0) ? pslverr0 : pslverr1;

    //--------------------------------------------------------------------------
    // Pads
    //--------------------------------------------------------------------------
    reg  rxd1 = 1'b1;
    wire txd0, txd1, irq0, irq1;
    wire dma_rx0, dma_tx0, dma_rx1, dma_tx1;
    reg  cts_n0 = 1'b0, cts_n1 = 1'b0;
    wire rts_n0, rts_n1;

    nexa_uart1_top dut_def (
        .clk(clk), .rst_n(rst_n),
        .psel(psel0), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(4'hF),
        .prdata(prdata0), .pready(pready0), .pslverr(pslverr0),
        .rxd_i(1'b1), .txd_o(txd0),
        .cts_n_i(cts_n0), .rts_n_o(rts_n0),
        .irq_o(irq0), .dma_rx_req_o(dma_rx0), .dma_tx_req_o(dma_tx0)
    );

    nexa_uart1_top #(.CLK_HZ(CLK_S), .BAUD(BAUD_S)) dut (
        .clk(clk), .rst_n(rst_n),
        .psel(psel1), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(4'hF),
        .prdata(prdata1), .pready(pready1), .pslverr(pslverr1),
        .rxd_i(rxd1), .txd_o(txd1),
        .cts_n_i(cts_n1), .rts_n_o(rts_n1),
        .irq_o(irq1), .dma_rx_req_o(dma_rx1), .dma_tx_req_o(dma_tx1)
    );

    //--------------------------------------------------------------------------
    // Bookkeeping
    //--------------------------------------------------------------------------
    localparam [11:0] R_DATA = 12'h000, R_STATUS = 12'h004, R_CTRL = 12'h008,
                      R_FRAME = 12'h00C, R_BAUD  = 12'h010, R_IEN  = 12'h014,
                      R_ISTAT = 12'h018, R_FCTL  = 12'h020, R_FLVL = 12'h024,
                      R_CMD   = 12'h028, R_TMO   = 12'h02C, R_CAP  = 12'h030,
                      R_VER   = 12'h034;
    localparam [31:0] C_TX = 32'h01, C_RX = 32'h02, C_CTS = 32'h08, C_RTS = 32'h10;

    integer    err_cnt = 0, chk_cnt = 0, i, k;
    reg [31:0] rd;

    task chk;
        input [8*32-1:0] name;
        input [31:0]     got;
        input [31:0]     exp;
        begin
            chk_cnt = chk_cnt + 1;
            if (got !== exp) begin
                err_cnt = err_cnt + 1;
                $display("[%0t] FAIL %0s: got %h expected %h", $time, name, got, exp);
            end
        end
    endtask

    task apb_wr;
        input [11:0] a;
        input [31:0] d;
        begin
            @(posedge clk); #1;
            psel = 1'b1; penable = 1'b0; pwrite = 1'b1; paddr = a; pwdata = d;
            @(posedge clk); #1 penable = 1'b1;
            @(posedge clk); #1 begin psel = 1'b0; penable = 1'b0; pwrite = 1'b0; end
        end
    endtask

    task apb_rd;
        input [11:0] a;
        begin
            @(posedge clk); #1;
            psel = 1'b1; penable = 1'b0; pwrite = 1'b0; paddr = a;
            @(posedge clk); #1 begin penable = 1'b1; rd = prdata; end
            @(posedge clk); #1 begin psel = 1'b0; penable = 1'b0; end
        end
    endtask

    task rdchk;
        input [8*32-1:0] name;
        input [11:0]     a;
        input [31:0]     exp;
        begin apb_rd(a); chk(name, rd, exp); end
    endtask

    task wait_rx;                                 // until RX level >= cnt
        input integer cnt;
        integer t;
        begin
            t = 0; rd = 0;
            tgt = 1;
            while (t < 4000) begin
                apb_rd(R_FLVL);
                if (rd[24:16] >= cnt) t = 100000;
                else begin #(BT / 2.0); t = t + 1; end
            end
            if (rd[24:16] < cnt) begin
                err_cnt = err_cnt + 1;
                $display("[%0t] FAIL wait_rx: level %0d < %0d", $time, rd[24:16], cnt);
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // Serial sender (8N1 into dut.rxd) and TXD decoder
    //--------------------------------------------------------------------------
    task send_byte;
        input [7:0] d;
        integer j;
        begin
            rxd1 = 1'b0;  #(BT);
            for (j = 0; j < 8; j = j + 1) begin rxd1 = d[j]; #(BT); end
            rxd1 = 1'b1;  #(BT);
        end
    endtask

    reg [7:0] mon_d [0:255];
    integer   mon_n = 0, mon_bad = 0;
    initial begin : mon
        reg [7:0] d;
        integer   j;
        forever begin
            wait (txd1 === 1'b1);
            wait (txd1 === 1'b0);
            #(BT / 2.0);
            if (txd1 === 1'b0) begin
                d = 8'd0;
                for (j = 0; j < 8; j = j + 1) begin #(BT); d[j] = txd1; end
                #(BT);
                if (txd1 !== 1'b1) mon_bad = mon_bad + 1;
                mon_d[mon_n] = d;
                mon_n = mon_n + 1;
            end
        end
    end

    real    edge_t [0:15];
    integer edge_n = 0;
    reg     edge_rec = 1'b0;
    always @(txd1) if (edge_rec && edge_n < 16) begin
        edge_t[edge_n] = $realtime;
        edge_n = edge_n + 1;
    end

    // send 0x55 and check every bit lasts exactly BITCLK clock cycles
    task tx_timing;
        real dt;
        begin
            tgt = 1;
            edge_n = 0; edge_rec = 1'b1;
            apb_wr(R_DATA, 32'h55);
            while (edge_n < 10) #(BT / 4.0);
            edge_rec = 1'b0;
            for (k = 1; k < 10; k = k + 1) begin
                dt = edge_t[k] - edge_t[k-1];
                chk_cnt = chk_cnt + 1;
                if (dt < BT - 0.5 || dt > BT + 0.5) begin
                    err_cnt = err_cnt + 1;
                    $display("[%0t] FAIL tx bit %0d lasts %f ns, expected %f", $time, k, dt, BT);
                end
            end
            #(BT * 3);
        end
    endtask

    initial begin
        #400_000_000;
        $display("TB RESULT: FAIL (watchdog)");
        $finish;
    end


    reg [7:0] pkt [0:63];
    integer   n;
    initial begin
        BT = BITCLK * 2.0 * HALF;
        for (i = 0; i < 64; i = i + 1) pkt[i] = (i * 37 + 11) ^ 8'hA5;
        repeat (8) @(posedge clk);
        #1 rst_n = 1'b1;
        repeat (4) @(posedge clk);

        $display("---- reset values at 100 MHz / 57600");
        tgt = 0;
        rdchk("def CTRL (off)",      R_CTRL, 32'h0);
        rdchk("def FRAME 8N1",       R_FRAME, 32'h3);
        rdchk("def BAUD 108+8/16",   R_BAUD, 32'h0008_006C);
        rdchk("def CAP fifo64 flow", R_CAP, 32'h5541_0603);
        chk("def txd idle", txd0, 1'b1);
        rdchk("def VERSION 1.1",     R_VER, 32'h0101_0000);
        tgt = 1;
        rdchk("scaled BAUD",         R_BAUD, ((BITCLK / 16) | ((BITCLK % 16) << 16)));

        $display("---- safe reset: nothing is sent until firmware enables TX");
        apb_wr(R_DATA, 32'h55);
        #(BT * 30);
        chk("no frame while disabled", mon_n, 0);
        apb_wr(R_CMD, 32'h1);                         // flush the queued byte
        #(BT);

        $display("---- TX exact bit time (fractional divisor)");
        apb_wr(R_CTRL, C_TX | C_RX | C_CTS | C_RTS);
        tx_timing;
        chk("tx 0x55 data", mon_d[0], 8'h55);

        $display("---- TX burst of 40 bytes (packet), FIFO 64");
        mon_n = 0;
        for (i = 0; i < 40; i = i + 1) begin tgt = 1; apb_wr(R_DATA, pkt[i]); end
        apb_rd(R_FLVL);  chk("tx queued", rd[8:0] > 30, 1'b1);
        while (mon_n < 40) #(BT);
        #(BT * 2);
        chk("burst count", mon_n, 40);
        for (i = 0; i < 40; i = i + 1) chk("burst order", mon_d[i], pkt[i]);
        chk("burst no bad stop", mon_bad, 0);

        $display("---- CTS holds a new frame, never cuts one");
        mon_n = 0;
        cts_n1 = 1'b1;
        #(BT * 2);                                     // let the CTS synchroniser settle
        tgt = 1; apb_wr(R_DATA, 32'h61); apb_wr(R_DATA, 32'h62);
        #(BT * 30);
        chk("CTS blocks", mon_n, 0);
        cts_n1 = 1'b0;
        while (mon_n < 2) #(BT);
        #(BT * 2);
        chk("CTS releases 1", mon_d[0], 8'h61);
        chk("CTS releases 2", mon_d[1], 8'h62);

        $display("---- RTS: radio is told to stop 4 entries before full");
        tgt = 1;
        #(BT * 4);
        chk("RTS ready when empty", rts_n1, 1'b0);
        for (i = 0; i < 59; i = i + 1) send_byte(pkt[i]);
        wait_rx(59);
        #(BT);  chk("RTS ready at 59", rts_n1, 1'b0);
        send_byte(pkt[59]);
        wait_rx(60);
        #(BT);  chk("RTS stop at 60", rts_n1, 1'b1);
        tgt = 1; apb_rd(R_STATUS); chk("STATUS RTS bit", rd[7], 1'b0);
        apb_rd(R_DATA);  chk("rx first", rd, pkt[0]);
        #(BT);  chk("RTS ready again", rts_n1, 1'b0);
        for (i = 1; i < 60; i = i + 1) begin apb_rd(R_DATA); chk("rx order", rd, pkt[i]); end

        $display("---- RX threshold interrupt at 32 bytes");
        apb_wr(R_FCTL, 32'h0000_0020);
        apb_wr(R_IEN,  32'h1);
        for (i = 0; i < 31; i = i + 1) send_byte(pkt[i]);
        wait_rx(31);
        #(BT);  chk("irq low at 31", irq1, 1'b0);
        chk("dma_rx_req low at 31", dma_rx1, 1'b0);
        send_byte(pkt[31]);
        wait_rx(32);
        #(BT);  chk("irq high at 32", irq1, 1'b1);
        chk("dma_rx_req high at 32", dma_rx1, 1'b1);
        chk("dma_tx_req idle (room)", dma_tx1, 1'b1);
        apb_wr(R_CMD, 32'h2);
        #(BT);  chk("irq low after flush", irq1, 1'b0);
        apb_rd(R_ISTAT); chk("no error flags", rd & 32'h178, 32'h0);

        $display("");
        $display("checks: %0d   errors: %0d", chk_cnt, err_cnt);
        if (err_cnt == 0) $display("TB RESULT: PASS");
        else              $display("TB RESULT: FAIL");
        $finish;
    end

endmodule
