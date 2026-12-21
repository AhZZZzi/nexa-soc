//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_uart_ss.v
//  Module      : tb_nexa_uart_ss
//  Description : Integration test of nexa_uart_ss. The bus is driven exactly
//                like nexa_soc_min does (one-hot apb_psel vector, response
//                vectors indexed by slot). Prints "TB RESULT: PASS" / "FAIL".
//  DUTs        : "dut"      all three ports on, ring of pads
//                           UART1.txd -> GPS.rxd, GPS.txd -> UART0.rxd,
//                           UART0.txd -> UART1.rxd
//                "dut_off"  UART1 not instantiated (EN_UART1 = 0)
//  Tests       : slot placement (CAP / VERSION at the right slot), shape of the
//                response vectors (nothing outside the own slots), isolation
//                between the three ports, slots of other blocks ignored,
//                serial ring through all three ports, irq / dma vectors,
//                a port that is switched off
//------------------------------------------------------------------------------
`timescale 1ns/1ps
`include "nexa_addr_map.vh"

module tb_nexa_uart_ss;

    localparam integer NS     = `NEXA_APB_NUM_SLOTS;
    localparam integer S0     = `NEXA_APB_UART0;
    localparam integer S1     = `NEXA_APB_UART1;
    localparam integer S2     = `NEXA_APB_UART_GPS;
    localparam integer CLK_S  = 1_000_000;
    localparam integer BAUD_S = 9600;
    localparam integer BITCLK = (CLK_S + BAUD_S / 2) / BAUD_S;       // 104
    localparam real    HALF   = 500000000.0 / CLK_S;
    localparam real    BT     = BITCLK * 2.0 * HALF;

    reg clk = 1'b0, rst_n = 1'b0;
    always #(HALF) clk = ~clk;

    // bus (SoC style)
    reg  [NS-1:0] psel_v = {NS{1'b0}};
    reg           penable = 1'b0, pwrite = 1'b0;
    reg  [11:0]   paddr = 12'd0;
    reg  [31:0]   pwdata = 32'd0;
    wire [NS-1:0]    pready_o, pslverr_o, pready_f, pslverr_f;
    wire [NS*32-1:0] prdata_o, prdata_f;

    // pads of dut
    wire u0_txd, u1_txd, g_txd, u1_rts_n;
    wire [2:0] irq, dmar, dmat;
    // pads of dut_off
    wire f_u0_txd, f_u1_txd, f_g_txd, f_u1_rts_n;
    wire [2:0] f_irq, f_dmar, f_dmat;

    nexa_uart_ss #(.CLK_HZ(CLK_S), .BAUD_UART0(BAUD_S), .BAUD_UART1(BAUD_S), .BAUD_GPS(BAUD_S)) dut (
        .clk(clk), .rst_n(rst_n),
        .apb_psel_i(psel_v), .apb_penable_i(penable), .apb_pwrite_i(pwrite),
        .apb_paddr_i(paddr), .apb_pwdata_i(pwdata), .apb_pstrb_i(4'hF),
        .apb_pready_o(pready_o), .apb_pslverr_o(pslverr_o), .apb_prdata_o(prdata_o),
        .uart0_rxd_i(g_txd),  .uart0_txd_o(u0_txd),
        .uart1_rxd_i(u0_txd), .uart1_txd_o(u1_txd),
        .uart1_cts_n_i(1'b0), .uart1_rts_n_o(u1_rts_n),
        .gps_rxd_i(u1_txd),   .gps_txd_o(g_txd),
        .irq_o(irq), .dma_rx_req_o(dmar), .dma_tx_req_o(dmat)
    );

    nexa_uart_ss #(.CLK_HZ(CLK_S), .BAUD_UART0(BAUD_S), .BAUD_UART1(BAUD_S), .BAUD_GPS(BAUD_S),
                   .EN_UART1(0)) dut_off (
        .clk(clk), .rst_n(rst_n),
        .apb_psel_i(psel_v), .apb_penable_i(penable), .apb_pwrite_i(pwrite),
        .apb_paddr_i(paddr), .apb_pwdata_i(pwdata), .apb_pstrb_i(4'hF),
        .apb_pready_o(pready_f), .apb_pslverr_o(pslverr_f), .apb_prdata_o(prdata_f),
        .uart0_rxd_i(1'b1), .uart0_txd_o(f_u0_txd),
        .uart1_rxd_i(1'b1), .uart1_txd_o(f_u1_txd),
        .uart1_cts_n_i(1'b0), .uart1_rts_n_o(f_u1_rts_n),
        .gps_rxd_i(1'b1),   .gps_txd_o(f_g_txd),
        .irq_o(f_irq), .dma_rx_req_o(f_dmar), .dma_tx_req_o(f_dmat)
    );

    //--------------------------------------------------------------------------
    // Bookkeeping and bus tasks
    //--------------------------------------------------------------------------
    localparam [11:0] R_DATA = 12'h000, R_STATUS = 12'h004, R_CTRL = 12'h008,
                      R_IEN  = 12'h014, R_ISTAT  = 12'h018, R_FCTL = 12'h020,
                      R_FLVL = 12'h024, R_CMD    = 12'h028, R_CAP  = 12'h030,
                      R_VER  = 12'h034;

    integer    err_cnt = 0, chk_cnt = 0, i, k;
    reg [31:0] rd;
    reg        err;
    reg [NS-1:0]    rdy_seen, err_seen;
    reg [NS*32-1:0] dat_seen;
    reg [NS-1:0]    rdy_seen_f, err_seen_f;
    reg [NS*32-1:0] dat_seen_f;

    task chk;
        input [8*40-1:0] name;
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

    // one APB access on a slot, like the SoC bus does it
    task acc;
        input integer slot;
        input         w;
        input [11:0]  a;
        input [31:0]  d;
        begin
            @(posedge clk); #1;
            psel_v = {{(NS-1){1'b0}}, 1'b1} << slot;
            penable = 1'b0; pwrite = w; paddr = a; pwdata = d;
            @(posedge clk); #1;
            penable = 1'b1;
            rd = prdata_o[slot*32 +: 32];  err = pslverr_o[slot];
            rdy_seen = pready_o; err_seen = pslverr_o; dat_seen = prdata_o;
            rdy_seen_f = pready_f; err_seen_f = pslverr_f; dat_seen_f = prdata_f;
            @(posedge clk); #1;
            psel_v = {NS{1'b0}}; penable = 1'b0; pwrite = 1'b0;
        end
    endtask

    task rdreg;  input integer slot; input [11:0] a; begin acc(slot, 1'b0, a, 32'd0); end endtask
    task wrreg;  input integer slot; input [11:0] a; input [31:0] d; begin acc(slot, 1'b1, a, d); end endtask

    // nothing may appear outside the three own slots
    task check_shape;
        input integer own;
        reg [31:0] dd;
        begin
            for (k = 0; k < NS; k = k + 1) begin
                if (k != S0 && k != S1 && k != S2) begin
                    dd = dat_seen[k*32 +: 32];
                    chk("shape: prdata outside slots", dd, 32'd0);
                    chk("shape: pready outside slots", rdy_seen[k], 1'b0);
                    chk("shape: pslverr outside slots", err_seen[k], 1'b0);
                end
            end
            chk("pready of the 3 slots", {rdy_seen[S2], rdy_seen[S1], rdy_seen[S0]}, 3'b111);
        end
    endtask

    task wait_rx;                                 // until RX level >= n on a slot
        input integer slot;
        input integer n;
        integer t;
        begin
            t = 0; rd = 0;
            while (rd[24:16] < n && t < 3000) begin
                rdreg(slot, R_FLVL);
                if (rd[24:16] < n) begin #(BT / 2.0); t = t + 1; end
            end
            if (rd[24:16] < n) begin
                err_cnt = err_cnt + 1;
                $display("[%0t] FAIL wait_rx slot %0d: level %0d < %0d", $time, slot, rd[24:16], n);
            end
        end
    endtask

    initial begin #200_000_000; $display("TB RESULT: FAIL (watchdog)"); $finish; end

    reg [7:0] msg [0:7];
    reg [15:0] sh0, sh1, sh2;
    integer pick, st;

    initial begin
        msg[0]="N"; msg[1]="E"; msg[2]="X"; msg[3]="A"; msg[4]="-"; msg[5]="S"; msg[6]="S"; msg[7]=8'h0A;
        repeat (8) @(posedge clk);
        #1 rst_n = 1'b1;
        repeat (4) @(posedge clk);

        $display("---- each port answers in its own slot (from nexa_addr_map.vh)");
        rdreg(S0, R_CAP);  chk("UART0 CAP",  rd, 32'h5541_0302);  check_shape(S0);
        rdreg(S1, R_CAP);  chk("UART1 CAP",  rd, 32'h5541_0603);  check_shape(S1);
        rdreg(S2, R_CAP);  chk("GPS CAP",    rd, 32'h5541_0502);  check_shape(S2);
        rdreg(S0, R_VER);  chk("UART0 VER",  rd, 32'h0101_0000);
        rdreg(S1, R_VER);  chk("UART1 VER",  rd, 32'h0101_0000);
        rdreg(S2, R_VER);  chk("GPS VER",    rd, 32'h0101_0000);
        rdreg(S0, R_CTRL); chk("UART0 CTRL reset (TX+RX)", rd, 32'h3);
        rdreg(S1, R_CTRL); chk("UART1 CTRL reset (off)",   rd, 32'h0);
        rdreg(S2, R_CTRL); chk("GPS CTRL reset (RX)",      rd, 32'h2);
        wrreg(S1, R_CAP, 32'hFFFF_FFFF);
        chk("RO write error in own slot", err, 1'b1);  check_shape(S1);

        $display("---- isolation: random writes to the three ports, shadow compare");
        sh0 = 16'h0001; sh1 = 16'h0001; sh2 = 16'h0001;
        for (i = 0; i < 300; i = i + 1) begin
            pick = ($random & 32'h7FFF) % 3;
            st   = $random;
            case (pick)
                0: begin wrreg(S0, R_FCTL, st); sh0 = st[15:0]; end
                1: begin wrreg(S1, R_FCTL, st); sh1 = st[15:0]; end
                default: begin wrreg(S2, R_FCTL, st); sh2 = st[15:0]; end
            endcase
            rdreg(S0, R_FCTL); chk("iso UART0 FCTL", rd, {16'd0, sh0});
            rdreg(S1, R_FCTL); chk("iso UART1 FCTL", rd, {16'd0, sh1});
            rdreg(S2, R_FCTL); chk("iso GPS FCTL",   rd, {16'd0, sh2});
        end
        wrreg(S0, R_FCTL, 32'h1); wrreg(S1, R_FCTL, 32'h1); wrreg(S2, R_FCTL, 32'h1);

        $display("---- slots of other blocks are ignored");
        wrreg(S1, R_CTRL, 32'h0);
        for (i = 0; i < NS; i = i + 1) if (i != S0 && i != S1 && i != S2) begin
            acc(i, 1'b1, R_CTRL, 32'h3F);
            chk("foreign slot: no pready", rdy_seen[i], 1'b0);
            chk("foreign slot: no pslverr", err_seen[i], 1'b0);
            chk("foreign slot: no data", dat_seen[i*32 +: 32], 32'd0);
        end
        rdreg(S0, R_CTRL); chk("UART0 CTRL untouched", rd, 32'h3);
        rdreg(S1, R_CTRL); chk("UART1 CTRL untouched", rd, 32'h0);
        rdreg(S2, R_CTRL); chk("GPS CTRL untouched",   rd, 32'h2);

        $display("---- serial ring: UART1 -> GPS -> UART0 -> UART1");
        wrreg(S1, R_CTRL, 32'h03);                         // UART1 TX+RX
        wrreg(S2, R_CTRL, 32'h03);                         // GPS TX+RX
        for (i = 0; i < 8; i = i + 1) wrreg(S1, R_DATA, msg[i]);
        wait_rx(S2, 8);
        for (i = 0; i < 8; i = i + 1) begin rdreg(S2, R_DATA); chk("GPS got from UART1", rd, msg[i]); end
        for (i = 0; i < 8; i = i + 1) wrreg(S2, R_DATA, msg[i] ^ 8'h20);
        wait_rx(S0, 8);
        for (i = 0; i < 8; i = i + 1) begin rdreg(S0, R_DATA); chk("UART0 got from GPS", rd, msg[i] ^ 8'h20); end
        for (i = 0; i < 8; i = i + 1) wrreg(S0, R_DATA, msg[i] ^ 8'h55);
        wait_rx(S1, 8);
        for (i = 0; i < 8; i = i + 1) begin rdreg(S1, R_DATA); chk("UART1 got from UART0", rd, msg[i] ^ 8'h55); end
        for (i = 0; i < 3; i = i + 1) begin
            rdreg(S0 + i, R_ISTAT);
            chk("ring: no error flags", rd & 32'h178, 32'h0);
        end
        chk("UART1 RTS not asserted at idle? (ready)", u1_rts_n, 1'b0);

        $display("---- irq and dma vectors");
        chk("irq idle", irq, 3'b000);
        wrreg(S0, R_IEN, 32'h1);                           // UART0 RX_THR
        wrreg(S1, R_CTRL, 32'h03);
        wrreg(S1, R_DATA, 8'h77);                          // goes UART1 -> GPS
        wait_rx(S2, 1);
        wrreg(S2, R_DATA, 8'h88);                          // GPS -> UART0
        wait_rx(S0, 1);
        #(BT);
        chk("irq[0] only", irq, 3'b001);
        chk("dma_rx[0] only", dmar & 3'b001, 3'b001);
        rdreg(S0, R_DATA); chk("UART0 data", rd, 8'h88);
        #(BT);
        chk("irq[0] falls", irq, 3'b000);
        rdreg(S2, R_DATA);

        $display("---- a port switched off (EN_UART1 = 0)");
        rdreg(S1, R_CAP);
        chk("off: pready", rdy_seen_f[S1], 1'b1);
        chk("off: pslverr", err_seen_f[S1], 1'b1);
        chk("off: no data", dat_seen_f[S1*32 +: 32], 32'd0);
        chk("off: txd high", f_u1_txd, 1'b1);
        chk("off: rts_n not asserted", f_u1_rts_n, 1'b1);
        chk("off: irq/dma low", {f_irq[1], f_dmar[1], f_dmat[1]}, 3'b000);
        rdreg(S0, R_CAP);
        chk("off: UART0 still there", dat_seen_f[S0*32 +: 32], 32'h5541_0302);
        rdreg(S2, R_CAP);
        chk("off: GPS still there", dat_seen_f[S2*32 +: 32], 32'h5541_0502);

        $display("");
        $display("checks: %0d   errors: %0d", chk_cnt, err_cnt);
        if (err_cnt == 0) $display("TB RESULT: PASS");
        else              $display("TB RESULT: FAIL");
        $finish;
    end
endmodule
