//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_axi_xbar.v
//  Module      : tb_nexa_axi_xbar
//  Description : Self-checking testbench for nexa_axi_xbar. It follows the
//                tables of nexa_addr_map.vh (masters, slaves, base/mask, CONN),
//                so it keeps working when masters or slaves are added.
//                  masters : NUM_M bus functional models (one read + one write
//                            in flight per master, as the xbar allows)
//                  slaves  : NUM_S behavioural slaves. They check that every
//                            address they see lies in their own window, that
//                            the W beats of a burst all come from the master
//                            that owns the write (data tag = AWID), WLAST and
//                            WSTRB pass through, and they return read data
//                            computed from the address and the slave number.
//  Clock/Reset : 100 MHz clock, active-low reset
//  Version     : 1.0
//  Tests       : T0 table sanity (aligned, non-overlapping windows, golden map)
//                T1 decode matrix: every master x every slave, read and write,
//                   first / second / last word of the window and the words just
//                   outside it. Reachable -> OKAY at the right slave, otherwise
//                   DECERR and no slave sees anything (this covers CONN)
//                T2 bursts of 2, 4, 8, 16 and 256 beats (read and write)
//                T3 DECERR bursts: read 8 beats, write 4 beats, then a normal
//                   access proves the bus is not stuck
//                T4 all masters read one shared slave back to back: no
//                   starvation, round-robin spread
//                T5 all masters write one shared slave: no interleaving
//                T6 every master reads and writes at the same time
//                T7 random traffic with random back-pressure on every channel
//                Final check: the number of AW / AR / W beats / R beats seen by
//                every slave equals what the masters sent to it.
//  Notes       : Prints "TB RESULT: PASS" or "TB RESULT: FAIL (n errors)".
//------------------------------------------------------------------------------
`timescale 1ns/1ps
`include "nexa_addr_map.vh"

module tb_nexa_axi_xbar;

    parameter N_RANDOM     = 60;      // random transactions per master (T7)
    parameter CHECK_GOLDEN = 1;       // compare with the map written below (7 slaves, 3 masters)
    parameter TIMEOUT_C    = 20000;   // clocks to wait for one transaction

    localparam NUM_M  = `NEXA_AXI_NUM_M;
    localparam NUM_S  = `NEXA_AXI_NUM_S;
    localparam ADDR_W = 32;
    localparam DATA_W = 32;
    localparam ID_W   = 4;
    localparam MAXB   = 272;          // beats stored per master read
    localparam LOGN   = 1024;         // request log depth per slave

    localparam [NUM_S*ADDR_W-1:0] T_BASE = `NEXA_AXI_SLV_BASE;
    localparam [NUM_S*ADDR_W-1:0] T_MASK = `NEXA_AXI_SLV_MASK;
    localparam [NUM_M*NUM_S-1:0]  T_CONN = `NEXA_AXI_CONN;

    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    //--------------------------------------------------------------------------
    // Bookkeeping
    //--------------------------------------------------------------------------
    integer errors = 0;
    integer seed   = 32'h5EED1234;

    task check(input cond, input [8*40:1] msg);
        begin
            if (!cond) begin
                errors = errors + 1;
                if (errors <= 30) $display("[%0t] CHECK FAILED: %0s", $time, msg);
            end
        end
    endtask

    task check_ctx(input cond, input [8*40:1] msg, input integer who, input [31:0] a);
        begin
            if (!cond) begin
                errors = errors + 1;
                if (errors <= 30) $display("[%0t] CHECK FAILED: %0s (agent %0d, addr %08x)", $time, msg, who, a);
            end
        end
    endtask

    function integer rnd;
        input integer n;
        begin
            rnd = ($random(seed) & 32'h7FFFFFFF) % n;
        end
    endfunction

    // data a slave returns for a read beat: depends on address and slave number
    function [31:0] rdata_f;
        input [31:0] a;
        input integer s;
        begin
            rdata_f = (a ^ 32'hA5C30000) + s;
        end
    endfunction

    // which slave must serve (master m, address a)? -1 = nobody (DECERR)
    function integer decode;
        input integer m;
        input [31:0] a;
        integer s;
        begin
            decode = -1;
            for (s = 0; s < NUM_S; s = s + 1)
                if (T_CONN[m*NUM_S + s] &&
                    ((a & T_MASK[s*ADDR_W +: ADDR_W]) == T_BASE[s*ADDR_W +: ADDR_W]))
                    decode = s;
        end
    endfunction

    function [31:0] win_last;           // last word of the window of slave s
        input integer s;
        begin
            win_last = (T_BASE[s*ADDR_W +: ADDR_W] | ~T_MASK[s*ADDR_W +: ADDR_W]) & 32'hFFFF_FFFC;
        end
    endfunction

    //--------------------------------------------------------------------------
    // DUT
    //--------------------------------------------------------------------------
    reg  [NUM_M*ID_W-1:0]       s_awid    = 0;
    reg  [NUM_M*ADDR_W-1:0]     s_awaddr  = 0;
    reg  [NUM_M*8-1:0]          s_awlen   = 0;
    reg  [NUM_M*3-1:0]          s_awsize  = 0;
    reg  [NUM_M*2-1:0]          s_awburst = 0;
    reg  [NUM_M-1:0]            s_awvalid = 0;
    wire [NUM_M-1:0]            s_awready;
    reg  [NUM_M*DATA_W-1:0]     s_wdata   = 0;
    reg  [NUM_M*(DATA_W/8)-1:0] s_wstrb   = 0;
    reg  [NUM_M-1:0]            s_wlast   = 0;
    reg  [NUM_M-1:0]            s_wvalid  = 0;
    wire [NUM_M-1:0]            s_wready;
    wire [NUM_M*ID_W-1:0]       s_bid;
    wire [NUM_M*2-1:0]          s_bresp;
    wire [NUM_M-1:0]            s_bvalid;
    reg  [NUM_M-1:0]            s_bready  = 0;
    reg  [NUM_M*ID_W-1:0]       s_arid    = 0;
    reg  [NUM_M*ADDR_W-1:0]     s_araddr  = 0;
    reg  [NUM_M*8-1:0]          s_arlen   = 0;
    reg  [NUM_M*3-1:0]          s_arsize  = 0;
    reg  [NUM_M*2-1:0]          s_arburst = 0;
    reg  [NUM_M-1:0]            s_arvalid = 0;
    wire [NUM_M-1:0]            s_arready;
    wire [NUM_M*ID_W-1:0]       s_rid;
    wire [NUM_M*DATA_W-1:0]     s_rdata;
    wire [NUM_M*2-1:0]          s_rresp;
    wire [NUM_M-1:0]            s_rlast;
    wire [NUM_M-1:0]            s_rvalid;
    reg  [NUM_M-1:0]            s_rready  = 0;

    wire [NUM_S*ID_W-1:0]       m_awid;
    wire [NUM_S*ADDR_W-1:0]     m_awaddr;
    wire [NUM_S*8-1:0]          m_awlen;
    wire [NUM_S*3-1:0]          m_awsize;
    wire [NUM_S*2-1:0]          m_awburst;
    wire [NUM_S-1:0]            m_awvalid;
    reg  [NUM_S-1:0]            m_awready = 0;
    wire [NUM_S*DATA_W-1:0]     m_wdata;
    wire [NUM_S*(DATA_W/8)-1:0] m_wstrb;
    wire [NUM_S-1:0]            m_wlast;
    wire [NUM_S-1:0]            m_wvalid;
    reg  [NUM_S-1:0]            m_wready  = 0;
    reg  [NUM_S*ID_W-1:0]       m_bid     = 0;
    reg  [NUM_S*2-1:0]          m_bresp   = 0;
    reg  [NUM_S-1:0]            m_bvalid  = 0;
    wire [NUM_S-1:0]            m_bready;
    wire [NUM_S*ID_W-1:0]       m_arid;
    wire [NUM_S*ADDR_W-1:0]     m_araddr;
    wire [NUM_S*8-1:0]          m_arlen;
    wire [NUM_S*3-1:0]          m_arsize;
    wire [NUM_S*2-1:0]          m_arburst;
    wire [NUM_S-1:0]            m_arvalid;
    reg  [NUM_S-1:0]            m_arready = 0;
    reg  [NUM_S*ID_W-1:0]       m_rid     = 0;
    reg  [NUM_S*DATA_W-1:0]     m_rdata   = 0;
    reg  [NUM_S*2-1:0]          m_rresp   = 0;
    reg  [NUM_S-1:0]            m_rlast   = 0;
    reg  [NUM_S-1:0]            m_rvalid  = 0;
    wire [NUM_S-1:0]            m_rready;

    nexa_axi_xbar #(
        .NUM_M(NUM_M), .NUM_S(NUM_S), .ADDR_W(ADDR_W), .DATA_W(DATA_W), .ID_W(ID_W),
        .SLV_BASE(T_BASE), .SLV_MASK(T_MASK), .CONN(T_CONN)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .s_awid(s_awid), .s_awaddr(s_awaddr), .s_awlen(s_awlen), .s_awsize(s_awsize),
        .s_awburst(s_awburst), .s_awvalid(s_awvalid), .s_awready(s_awready),
        .s_wdata(s_wdata), .s_wstrb(s_wstrb), .s_wlast(s_wlast),
        .s_wvalid(s_wvalid), .s_wready(s_wready),
        .s_bid(s_bid), .s_bresp(s_bresp), .s_bvalid(s_bvalid), .s_bready(s_bready),
        .s_arid(s_arid), .s_araddr(s_araddr), .s_arlen(s_arlen), .s_arsize(s_arsize),
        .s_arburst(s_arburst), .s_arvalid(s_arvalid), .s_arready(s_arready),
        .s_rid(s_rid), .s_rdata(s_rdata), .s_rresp(s_rresp), .s_rlast(s_rlast),
        .s_rvalid(s_rvalid), .s_rready(s_rready),
        .m_awid(m_awid), .m_awaddr(m_awaddr), .m_awlen(m_awlen), .m_awsize(m_awsize),
        .m_awburst(m_awburst), .m_awvalid(m_awvalid), .m_awready(m_awready),
        .m_wdata(m_wdata), .m_wstrb(m_wstrb), .m_wlast(m_wlast),
        .m_wvalid(m_wvalid), .m_wready(m_wready),
        .m_bid(m_bid), .m_bresp(m_bresp), .m_bvalid(m_bvalid), .m_bready(m_bready),
        .m_arid(m_arid), .m_araddr(m_araddr), .m_arlen(m_arlen), .m_arsize(m_arsize),
        .m_arburst(m_arburst), .m_arvalid(m_arvalid), .m_arready(m_arready),
        .m_rid(m_rid), .m_rdata(m_rdata), .m_rresp(m_rresp), .m_rlast(m_rlast),
        .m_rvalid(m_rvalid), .m_rready(m_rready)
    );

    //--------------------------------------------------------------------------
    // Counters (what the masters sent vs. what the slaves saw)
    //--------------------------------------------------------------------------
    integer exp_aw [0:NUM_S-1];
    integer exp_ar [0:NUM_S-1];
    integer exp_wb [0:NUM_S-1];
    integer exp_rb [0:NUM_S-1];
    integer slv_aw_cnt [0:NUM_S-1];
    integer slv_ar_cnt [0:NUM_S-1];
    integer slv_wb_cnt [0:NUM_S-1];
    integer slv_rb_cnt [0:NUM_S-1];

    //--------------------------------------------------------------------------
    // Master side: handshake monitors and response capture
    //--------------------------------------------------------------------------
    reg  [NUM_M-1:0] aw_hs = 0, w_hs = 0, ar_hs = 0, r_done_v = 0;
    integer          b_cnt    [0:NUM_M-1];
    reg  [1:0]       b_resp_c [0:NUM_M-1];
    reg  [ID_W-1:0]  b_id_c   [0:NUM_M-1];
    integer          r_n      [0:NUM_M-1];
    integer          m_rdy    [0:NUM_M-1];
    reg  [31:0]      rd_data  [0:NUM_M*MAXB-1];
    reg  [1:0]       rd_resp  [0:NUM_M*MAXB-1];
    reg  [ID_W-1:0]  rd_id    [0:NUM_M*MAXB-1];
    reg              rd_last  [0:NUM_M*MAXB-1];

    integer mk;
    always @(posedge clk) begin
        for (mk = 0; mk < NUM_M; mk = mk + 1) begin
            aw_hs[mk] <= s_awvalid[mk] & s_awready[mk];
            w_hs[mk]  <= s_wvalid[mk]  & s_wready[mk];
            ar_hs[mk] <= s_arvalid[mk] & s_arready[mk];
            if (s_bvalid[mk] && s_bready[mk]) begin
                b_cnt[mk]    = b_cnt[mk] + 1;
                b_resp_c[mk] = s_bresp[mk*2 +: 2];
                b_id_c[mk]   = s_bid[mk*ID_W +: ID_W];
            end
            if (s_rvalid[mk] && s_rready[mk]) begin
                if (r_n[mk] < MAXB) begin
                    rd_data[mk*MAXB + r_n[mk]] = s_rdata[mk*DATA_W +: DATA_W];
                    rd_resp[mk*MAXB + r_n[mk]] = s_rresp[mk*2 +: 2];
                    rd_id  [mk*MAXB + r_n[mk]] = s_rid[mk*ID_W +: ID_W];
                    rd_last[mk*MAXB + r_n[mk]] = s_rlast[mk];
                end
                r_n[mk] = r_n[mk] + 1;
                if (s_rlast[mk]) r_done_v[mk] = 1'b1;
            end
            s_bready[mk] <= (m_rdy[mk] >= 100) ? 1'b1 : (rnd(100) < m_rdy[mk]);
            s_rready[mk] <= (m_rdy[mk] >= 100) ? 1'b1 : (rnd(100) < m_rdy[mk]);
        end
    end

    //--------------------------------------------------------------------------
    // Master bus functional models
    //--------------------------------------------------------------------------
    task automatic do_write(input integer m, input [31:0] addr, input integer len,
                            input [3:0] id, input integer wgap);
        integer c, b0, s_t;
        reg [1:0] exp_r;
        begin
            s_t   = decode(m, addr);
            exp_r = (s_t >= 0) ? 2'b00 : 2'b11;
            if (s_t >= 0) begin
                exp_aw[s_t] = exp_aw[s_t] + 1;
                exp_wb[s_t] = exp_wb[s_t] + len + 1;
            end
            b0 = b_cnt[m];
            @(posedge clk); #1;
            s_awvalid[m]               = 1'b1;
            s_awid   [m*ID_W   +: ID_W]   = id;
            s_awaddr [m*ADDR_W +: ADDR_W] = addr;
            s_awlen  [m*8      +: 8]      = len;
            s_awsize [m*3      +: 3]      = 3'd2;
            s_awburst[m*2      +: 2]      = 2'b01;
            fork
                begin : aw_t
                    @(posedge clk); #1;
                    while (!aw_hs[m]) begin @(posedge clk); #1; end
                    s_awvalid[m] = 1'b0;
                end
                begin : w_t
                    integer j;
                    for (j = 0; j <= len; j = j + 1) begin
                        if (wgap > 0 && rnd(100) < wgap) begin
                            s_wvalid[m] = 1'b0;
                            repeat (1 + rnd(3)) begin @(posedge clk); #1; end
                        end
                        s_wvalid[m]                = 1'b1;
                        s_wdata[m*DATA_W +: DATA_W] = {id, 8'hC3, j[19:0]};
                        s_wstrb[m*4 +: 4]           = (j % 15) + 1;
                        s_wlast[m]                  = (j == len);
                        @(posedge clk); #1;
                        while (!w_hs[m]) begin @(posedge clk); #1; end
                    end
                    s_wvalid[m] = 1'b0;
                    s_wlast[m]  = 1'b0;
                end
            join
            c = 0;
            while (b_cnt[m] == b0 && c < TIMEOUT_C) begin @(posedge clk); c = c + 1; end
            check_ctx(b_cnt[m] == b0 + 1,   "write: B response missing or doubled", m, addr);
            check_ctx(b_resp_c[m] == exp_r, "write: wrong BRESP",                    m, addr);
            check_ctx(b_id_c[m] == id,      "write: wrong BID",                      m, addr);
        end
    endtask

    task automatic do_read(input integer m, input [31:0] addr, input integer len, input [3:0] id);
        integer c, i, s_t;
        reg [1:0] exp_r;
        begin
            s_t   = decode(m, addr);
            exp_r = (s_t >= 0) ? 2'b00 : 2'b11;
            if (s_t >= 0) begin
                exp_ar[s_t] = exp_ar[s_t] + 1;
                exp_rb[s_t] = exp_rb[s_t] + len + 1;
            end
            r_n[m] = 0;
            r_done_v[m] = 1'b0;
            @(posedge clk); #1;
            s_arvalid[m]                  = 1'b1;
            s_arid   [m*ID_W   +: ID_W]   = id;
            s_araddr [m*ADDR_W +: ADDR_W] = addr;
            s_arlen  [m*8      +: 8]      = len;
            s_arsize [m*3      +: 3]      = 3'd2;
            s_arburst[m*2      +: 2]      = 2'b01;
            @(posedge clk); #1;
            while (!ar_hs[m]) begin @(posedge clk); #1; end
            s_arvalid[m] = 1'b0;
            c = 0;
            while (!r_done_v[m] && c < TIMEOUT_C) begin @(posedge clk); c = c + 1; end
            check_ctx(r_done_v[m],      "read: no RLAST (timeout)",      m, addr);
            check_ctx(r_n[m] == len + 1, "read: wrong number of beats",  m, addr);
            for (i = 0; i <= len && i < r_n[m] && i < MAXB; i = i + 1) begin
                check_ctx(rd_resp[m*MAXB + i] == exp_r,   "read: wrong RRESP",  m, addr + 4*i);
                check_ctx(rd_id  [m*MAXB + i] == id,      "read: wrong RID",    m, addr + 4*i);
                check_ctx(rd_last[m*MAXB + i] == (i == len), "read: RLAST misplaced", m, addr + 4*i);
                if (s_t >= 0)
                    check_ctx(rd_data[m*MAXB + i] === rdata_f(addr + 4*i, s_t),
                              "read: wrong RDATA", m, addr + 4*i);
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // Slave behavioural models
    //--------------------------------------------------------------------------
    integer          sl_rdy   [0:NUM_S-1];      // ready probability in percent
    integer          w_st     [0:NUM_S-1];
    integer          r_st     [0:NUM_S-1];
    reg  [ID_W-1:0]  w_id_q   [0:NUM_S-1];
    reg  [ID_W-1:0]  r_id_q   [0:NUM_S-1];
    reg  [31:0]      w_addr_q [0:NUM_S-1];
    reg  [31:0]      r_addr_q [0:NUM_S-1];
    integer          w_len_q  [0:NUM_S-1];
    integer          r_len_q  [0:NUM_S-1];
    integer          w_beat   [0:NUM_S-1];
    integer          r_beat   [0:NUM_S-1];
    integer          ar_log_n [0:NUM_S-1];
    integer          aw_log_n [0:NUM_S-1];
    reg  [ID_W-1:0]  ar_log   [0:NUM_S*LOGN-1];
    reg  [ID_W-1:0]  aw_log   [0:NUM_S*LOGN-1];

    task present_r(input integer k);
        begin
            m_rvalid[k]                   <= 1'b1;
            m_rdata [k*DATA_W +: DATA_W]  <= rdata_f(r_addr_q[k] + 4*r_beat[k], k);
            m_rid   [k*ID_W   +: ID_W]    <= r_id_q[k];
            m_rresp [k*2      +: 2]       <= 2'b00;
            m_rlast [k]                   <= (r_beat[k] == r_len_q[k]);
        end
    endtask

    integer sk;
    always @(posedge clk) begin
        if (!rst_n) begin
            for (sk = 0; sk < NUM_S; sk = sk + 1) begin
                w_st[sk] = 0;  r_st[sk] = 0;
                w_beat[sk] = 0; r_beat[sk] = 0;
                m_awready[sk] <= 1'b0; m_wready[sk] <= 1'b0; m_bvalid[sk] <= 1'b0;
                m_arready[sk] <= 1'b0; m_rvalid[sk] <= 1'b0; m_rlast[sk]  <= 1'b0;
            end
        end else begin
            for (sk = 0; sk < NUM_S; sk = sk + 1) begin
                //---------------- write channel ----------------
                case (w_st[sk])
                    0: begin
                        m_wready[sk] <= 1'b0;
                        if (m_awvalid[sk] && m_awready[sk]) begin
                            w_id_q  [sk] = m_awid  [sk*ID_W   +: ID_W];
                            w_addr_q[sk] = m_awaddr[sk*ADDR_W +: ADDR_W];
                            w_len_q [sk] = m_awlen [sk*8      +: 8];
                            w_beat  [sk] = 0;
                            slv_aw_cnt[sk] = slv_aw_cnt[sk] + 1;
                            if (aw_log_n[sk] < LOGN) begin
                                aw_log[sk*LOGN + aw_log_n[sk]] = w_id_q[sk];
                                aw_log_n[sk] = aw_log_n[sk] + 1;
                            end
                            check_ctx((w_addr_q[sk] & T_MASK[sk*ADDR_W +: ADDR_W]) == T_BASE[sk*ADDR_W +: ADDR_W],
                                      "slave: AW address outside its window", sk, w_addr_q[sk]);
                            m_awready[sk] <= 1'b0;
                            w_st[sk] = 1;
                        end else begin
                            m_awready[sk] <= (rnd(100) < sl_rdy[sk]);
                        end
                    end
                    1: begin
                        m_awready[sk] <= 1'b0;
                        if (m_wvalid[sk] && m_wready[sk]) begin
                            slv_wb_cnt[sk] = slv_wb_cnt[sk] + 1;
                            check_ctx(m_wdata[sk*DATA_W + 28 +: 4] == w_id_q[sk],
                                      "slave: W beat of another master", sk, w_addr_q[sk]);
                            check_ctx(m_wstrb[sk*4 +: 4] == ((w_beat[sk] % 15) + 1),
                                      "slave: WSTRB not passed through", sk, w_addr_q[sk]);
                            check_ctx(m_wlast[sk] == (w_beat[sk] == w_len_q[sk]),
                                      "slave: WLAST misplaced", sk, w_addr_q[sk]);
                            if (m_wlast[sk]) begin
                                w_st[sk] = 2;
                                m_wready[sk] <= 1'b0;
                            end else begin
                                w_beat[sk] = w_beat[sk] + 1;
                                m_wready[sk] <= (rnd(100) < sl_rdy[sk]);
                            end
                        end else begin
                            m_wready[sk] <= (rnd(100) < sl_rdy[sk]);
                        end
                    end
                    2: begin
                        m_wready[sk] <= 1'b0;
                        if (m_bvalid[sk] && m_bready[sk]) begin
                            m_bvalid[sk] <= 1'b0;
                            w_st[sk] = 0;
                        end else if (!m_bvalid[sk]) begin
                            if (rnd(100) < sl_rdy[sk]) begin
                                m_bvalid[sk]              <= 1'b1;
                                m_bid  [sk*ID_W +: ID_W]  <= w_id_q[sk];
                                m_bresp[sk*2    +: 2]     <= 2'b00;
                            end
                        end
                    end
                    default: w_st[sk] = 0;
                endcase

                //---------------- read channel ----------------
                case (r_st[sk])
                    0: begin
                        if (m_arvalid[sk] && m_arready[sk]) begin
                            r_id_q  [sk] = m_arid  [sk*ID_W   +: ID_W];
                            r_addr_q[sk] = m_araddr[sk*ADDR_W +: ADDR_W];
                            r_len_q [sk] = m_arlen [sk*8      +: 8];
                            r_beat  [sk] = 0;
                            slv_ar_cnt[sk] = slv_ar_cnt[sk] + 1;
                            if (ar_log_n[sk] < LOGN) begin
                                ar_log[sk*LOGN + ar_log_n[sk]] = r_id_q[sk];
                                ar_log_n[sk] = ar_log_n[sk] + 1;
                            end
                            check_ctx((r_addr_q[sk] & T_MASK[sk*ADDR_W +: ADDR_W]) == T_BASE[sk*ADDR_W +: ADDR_W],
                                      "slave: AR address outside its window", sk, r_addr_q[sk]);
                            m_arready[sk] <= 1'b0;
                            r_st[sk] = 1;
                        end else begin
                            m_arready[sk] <= (rnd(100) < sl_rdy[sk]);
                        end
                    end
                    1: begin
                        m_arready[sk] <= 1'b0;
                        if (m_rvalid[sk] && m_rready[sk]) begin
                            slv_rb_cnt[sk] = slv_rb_cnt[sk] + 1;
                            if (r_beat[sk] == r_len_q[sk]) begin
                                m_rvalid[sk] <= 1'b0;
                                m_rlast [sk] <= 1'b0;
                                r_st[sk] = 0;
                            end else begin
                                r_beat[sk] = r_beat[sk] + 1;
                                if (rnd(100) < sl_rdy[sk]) begin
                                    present_r(sk);
                                end else begin
                                    m_rvalid[sk] <= 1'b0;
                                    m_rlast [sk] <= 1'b0;
                                end
                            end
                        end else if (!m_rvalid[sk]) begin
                            if (rnd(100) < sl_rdy[sk]) present_r(sk);
                        end
                    end
                    default: r_st[sk] = 0;
                endcase
            end
        end
    end

    //--------------------------------------------------------------------------
    // Traffic programs (one driver process per master, started together)
    //--------------------------------------------------------------------------
    localparam PM_RD = 1, PM_WR = 2, PM_MIX = 3, PM_RANDOM = 4;
    integer prog_mode = 0;
    integer prog_n    = 0;
    integer common_s  = -1;                     // a slave every master can reach
    reg [NUM_M-1:0] go = 0, done_v = 0;

    function [31:0] cont_addr;                  // distinct addresses per master and index
        input integer m;
        input integer t;
        begin
            cont_addr = T_BASE[common_s*ADDR_W +: ADDR_W] + m * 32'h400 + t * 16;
        end
    endfunction

    function [31:0] cont_addr2;                 // second area, used for the writes of T6
        input integer m;
        input integer t;
        begin
            cont_addr2 = T_BASE[common_s*ADDR_W +: ADDR_W] + 32'h8000 + m * 32'h400 + t * 16;
        end
    endfunction

    task automatic run_program(input integer m);
        integer t, s, op, len, wg;
        reg [31:0] a;
        reg [3:0]  id;
        begin
            case (prog_mode)
                PM_RD: begin
                    for (t = 0; t < prog_n; t = t + 1) do_read(m, cont_addr(m, t), 3, m);
                end
                PM_WR: begin
                    for (t = 0; t < prog_n; t = t + 1) do_write(m, cont_addr(m, t), 3, m, 0);
                end
                PM_MIX: begin
                    for (t = 0; t < prog_n; t = t + 1) begin
                        fork
                            do_read (m, cont_addr (m, t), 3, m);
                            do_write(m, cont_addr2(m, t), 3, m, 0);
                        join
                    end
                end
                PM_RANDOM: begin
                    for (t = 0; t < prog_n; t = t + 1) begin
                        op = rnd(2);
                        s  = rnd(NUM_S);
                        a  = T_BASE[s*ADDR_W +: ADDR_W] | ($random(seed) & ~T_MASK[s*ADDR_W +: ADDR_W] & 32'hFFFF_FFFC);
                        if (rnd(100) < 12) a = $random(seed) & 32'hFFFF_FFFC;      // anywhere
                        len = (rnd(10) == 0) ? 15 : rnd(8);
                        id  = rnd(16);
                        wg  = (rnd(2) == 0) ? 0 : 40;
                        if (op == 0) do_read (m, a, len, id);
                        else         do_write(m, a, len, id, wg);
                    end
                end
                default: ;
            endcase
        end
    endtask

    genvar g;
    generate
        for (g = 0; g < NUM_M; g = g + 1) begin : g_drv
            initial begin
                forever begin
                    wait (go[g] === 1'b1);
                    run_program(g);
                    done_v[g] = 1'b1;
                    wait (go[g] === 1'b0);
                    done_v[g] = 1'b0;
                end
            end
        end
    endgenerate

    task run_all(input integer mode, input integer n);
        integer c;
        begin
            prog_mode = mode;
            prog_n    = n;
            @(posedge clk); #1;
            go = {NUM_M{1'b1}};
            c = 0;
            while (done_v !== {NUM_M{1'b1}} && c < 40 * TIMEOUT_C) begin @(posedge clk); c = c + 1; end
            check(done_v === {NUM_M{1'b1}}, "masters did not finish (hang)");
            go = {NUM_M{1'b0}};
            c = 0;
            while (done_v !== {NUM_M{1'b0}} && c < 100) begin @(posedge clk); c = c + 1; end
        end
    endtask

    task compare_counters(input [8*20:1] where);
        integer s;
        begin
            repeat (20) @(posedge clk);
            for (s = 0; s < NUM_S; s = s + 1) begin
                check_ctx(slv_aw_cnt[s] == exp_aw[s], "slave AW count != master writes", s, where[31:0]);
                check_ctx(slv_ar_cnt[s] == exp_ar[s], "slave AR count != master reads",  s, where[31:0]);
                check_ctx(slv_wb_cnt[s] == exp_wb[s], "slave W beats != master beats",   s, where[31:0]);
                check_ctx(slv_rb_cnt[s] == exp_rb[s], "slave R beats != master beats",   s, where[31:0]);
            end
        end
    endtask

    task set_all_ready(input integer slave_pct, input integer master_pct);
        integer i;
        begin
            for (i = 0; i < NUM_S; i = i + 1) sl_rdy[i] = slave_pct;
            for (i = 0; i < NUM_M; i = i + 1) m_rdy[i]  = master_pct;
        end
    endtask

    //--------------------------------------------------------------------------
    // Test sequence
    //--------------------------------------------------------------------------
    integer i, j, m, s, t, n, c, spread, lo, hi;
    integer cnt [0:NUM_M-1];
    reg [31:0] a0, a1, a2;

    initial begin
        for (i = 0; i < NUM_S; i = i + 1) begin
            exp_aw[i] = 0; exp_ar[i] = 0; exp_wb[i] = 0; exp_rb[i] = 0;
            slv_aw_cnt[i] = 0; slv_ar_cnt[i] = 0; slv_wb_cnt[i] = 0; slv_rb_cnt[i] = 0;
            sl_rdy[i] = 100; ar_log_n[i] = 0; aw_log_n[i] = 0;
            w_st[i] = 0; r_st[i] = 0;
        end
        for (i = 0; i < NUM_M; i = i + 1) begin
            b_cnt[i] = 0; r_n[i] = 0; m_rdy[i] = 100;
        end
        // a slave that every master may reach (for the contention tests)
        for (s = NUM_S - 1; s >= 0; s = s - 1) begin
            n = 1;
            for (m = 0; m < NUM_M; m = m + 1) if (!T_CONN[m*NUM_S + s]) n = 0;
            if (n) common_s = s;
        end

        repeat (6) @(posedge clk);
        #1 rst_n = 1'b1;
        repeat (4) @(posedge clk);

        //----------------------------------------------------------------------
        $display("T0  address table sanity (%0d masters, %0d slaves)", NUM_M, NUM_S);
        for (s = 0; s < NUM_S; s = s + 1) begin
            a0 = T_BASE[s*ADDR_W +: ADDR_W];
            a1 = T_MASK[s*ADDR_W +: ADDR_W];
            check_ctx((a0 & ~a1) == 32'd0,               "table: BASE not aligned to its window", s, a0);
            check_ctx(((~a1) & ((~a1) + 32'd1)) == 32'd0, "table: MASK is not a contiguous window", s, a1);
            for (t = s + 1; t < NUM_S; t = t + 1) begin
                a2 = T_BASE[t*ADDR_W +: ADDR_W];
                check_ctx(!((a0 & T_MASK[t*ADDR_W +: ADDR_W]) == a2) &&
                          !((a2 & a1) == a0),            "table: two windows overlap", s, a0);
            end
        end
        if (CHECK_GOLDEN && NUM_S >= 7 && NUM_M >= 3) begin
            check(decode(0, 32'h0000_0000) == 0, "golden: CPU 0x00000000 -> ROM");
            check(decode(0, 32'h1000_0000) == 1, "golden: CPU 0x10000000 -> SRAM");
            check(decode(0, 32'h2000_0000) == 2, "golden: CPU 0x20000000 -> DMA cfg");
            check(decode(0, 32'h2001_0000) == 3, "golden: CPU 0x20010000 -> NPU cfg");
            check(decode(0, 32'h2002_0000) == 4, "golden: CPU 0x20020000 -> CAM cfg");
            check(decode(0, 32'h4000_0000) == 5, "golden: CPU 0x40000000 -> APB");
            check(decode(0, 32'h8000_0000) == 6, "golden: CPU 0x80000000 -> DDR");
            check(decode(0, 32'h3000_0000) == -1, "golden: CPU 0x30000000 unmapped");
            check(decode(0, 32'h1008_0000) == -1, "golden: CPU just above SRAM unmapped");
            check(decode(1, 32'h1000_0000) == 1, "golden: DMA reaches SRAM");
            check(decode(1, 32'h8000_0000) == 6, "golden: DMA reaches DDR");
            check(decode(1, 32'h0000_0000) == -1, "golden: DMA blocked from ROM");
            check(decode(1, 32'h2002_0000) == -1, "golden: DMA blocked from CAM cfg");
            check(decode(1, 32'h4000_0000) == -1, "golden: DMA blocked from APB");
            check(decode(2, 32'h1000_0000) == 1, "golden: NPU reaches SRAM");
            check(decode(2, 32'h8000_0000) == 6, "golden: NPU reaches DDR");
            check(decode(2, 32'h2001_0000) == -1, "golden: NPU blocked from NPU cfg");
            check(decode(2, 32'h4000_0000) == -1, "golden: NPU blocked from APB");
            if (NUM_S >= 8) begin
                check(decode(0, 32'h2003_0000) == 7,  "golden: CPU 0x20030000 -> CAM1 cfg");
                check(decode(1, 32'h2003_0000) == -1, "golden: DMA blocked from CAM1 cfg");
                check(decode(2, 32'h2003_0000) == -1, "golden: NPU blocked from CAM1 cfg");
                if (NUM_S >= 9 && NUM_M >= 4) begin
                    check(decode(0, 32'h2004_0000) == 8,  "golden: CPU 0x2004_0000 -> VISION cfg");
                    check(decode(1, 32'h2004_0000) == -1, "golden: DMA blocked from VISION cfg");
                    check(decode(2, 32'h2004_0000) == -1, "golden: NPU blocked from VISION cfg");
                    check(decode(3, 32'h1000_0000) == 1,  "golden: VISION reaches SRAM");
                    check(decode(3, 32'h8000_0000) == 6,  "golden: VISION reaches DDR");
                    check(decode(3, 32'h2004_0000) == -1, "golden: VISION blocked from VISION cfg");
                    check(decode(3, 32'h4000_0000) == -1, "golden: VISION blocked from APB");
                end
            end
        end

        //----------------------------------------------------------------------
        $display("T1  decode matrix: every master x every slave, window edges and outside");
        for (m = 0; m < NUM_M; m = m + 1) begin
            for (s = 0; s < NUM_S; s = s + 1) begin
                a0 = T_BASE[s*ADDR_W +: ADDR_W];
                do_read (m, a0,                       0, m);
                do_read (m, a0 + 32'd4,               0, m);
                do_read (m, win_last(s),              0, m);
                do_write(m, a0,                       0, m, 0);
                do_write(m, win_last(s),              0, m, 0);
                do_read (m, a0 - 32'd4,               0, m);      // just below the window
                do_read (m, win_last(s) + 32'd4,      0, m);      // just above the window
                do_write(m, win_last(s) + 32'd4,      0, m, 0);
            end
            do_read (m, 32'h3000_0000, 0, m);                     // unmapped
            do_write(m, 32'h7FFF_FFFC, 0, m, 0);
        end
        compare_counters("T1");

        //----------------------------------------------------------------------
        $display("T2  bursts of 2, 4, 8, 16 and 256 beats");
        for (m = 0; m < NUM_M; m = m + 1) begin
            for (s = 0; s < NUM_S; s = s + 1) begin
                if (decode(m, T_BASE[s*ADDR_W +: ADDR_W]) == s) begin
                    a0 = T_BASE[s*ADDR_W +: ADDR_W];
                    do_read (m, a0, 1,   m);
                    do_read (m, a0, 3,   m);
                    do_read (m, a0, 7,   m);
                    do_read (m, a0, 15,  m);
                    do_read (m, a0, 255, m);
                    do_write(m, a0, 1,   m, 0);
                    do_write(m, a0, 3,   m, 0);
                    do_write(m, a0, 7,   m, 0);
                    do_write(m, a0, 15,  m, 0);
                    do_write(m, a0, 255, m, 0);
                end
            end
        end
        compare_counters("T2");

        //----------------------------------------------------------------------
        $display("T3  DECERR bursts and recovery");
        for (m = 0; m < NUM_M; m = m + 1) begin
            do_read (m, 32'h3000_0000, 7,  m);
            do_write(m, 32'h3000_0000, 3,  m, 0);
            do_read (m, 32'h3000_0000, 0,  m);
            do_write(m, 32'h3000_0000, 0,  m, 30);
            // a normal access right after proves the bus is not stuck
            do_read (m, T_BASE[((common_s < 0) ? 0 : common_s)*ADDR_W +: ADDR_W], 0, m);
            do_write(m, 32'h3000_0000, 15, m, 0);
            do_read (m, 32'h3000_0000, 255, m);
        end
        compare_counters("T3");

        //----------------------------------------------------------------------
        if (common_s >= 0) begin
            $display("T4  %0d masters read slave %0d back to back (round robin, no starvation)", NUM_M, common_s);
            ar_log_n[common_s] = 0;
            run_all(PM_RD, 12);
            compare_counters("T4");
            for (m = 0; m < NUM_M; m = m + 1) cnt[m] = 0;
            spread = 0;
            for (n = 0; n < ar_log_n[common_s]; n = n + 1) begin
                if (ar_log[common_s*LOGN + n] < NUM_M) cnt[ar_log[common_s*LOGN + n]] = cnt[ar_log[common_s*LOGN + n]] + 1;
                if (n < (12 - 1) * NUM_M) begin          // while every master still has requests
                    lo = cnt[0]; hi = cnt[0];
                    for (m = 1; m < NUM_M; m = m + 1) begin
                        if (cnt[m] < lo) lo = cnt[m];
                        if (cnt[m] > hi) hi = cnt[m];
                    end
                    if (hi - lo > spread) spread = hi - lo;
                end
            end
            for (m = 0; m < NUM_M; m = m + 1)
                check_ctx(cnt[m] == 12, "T4: master did not get all its reads", m, 32'd0);
            check(spread <= 2, "T4: grant order is not round robin");
            $display("    served %0d requests, max grant spread %0d", ar_log_n[common_s], spread);

            //------------------------------------------------------------------
            $display("T5  %0d masters write slave %0d back to back (no interleaving)", NUM_M, common_s);
            aw_log_n[common_s] = 0;
            run_all(PM_WR, 12);
            compare_counters("T5");
            for (m = 0; m < NUM_M; m = m + 1) cnt[m] = 0;
            for (n = 0; n < aw_log_n[common_s]; n = n + 1)
                if (aw_log[common_s*LOGN + n] < NUM_M) cnt[aw_log[common_s*LOGN + n]] = cnt[aw_log[common_s*LOGN + n]] + 1;
            for (m = 0; m < NUM_M; m = m + 1)
                check_ctx(cnt[m] == 12, "T5: master did not get all its writes", m, 32'd0);

            //------------------------------------------------------------------
            $display("T6  every master reads and writes at the same time");
            run_all(PM_MIX, 10);
            compare_counters("T6");
        end else begin
            $display("T4..T6 skipped: no slave is reachable by every master");
        end

        //----------------------------------------------------------------------
        $display("T7  random traffic, %0d transactions per master, random back-pressure", N_RANDOM);
        for (t = 0; t < 3; t = t + 1) begin
            for (i = 0; i < NUM_S; i = i + 1) sl_rdy[i] = (t == 0) ? 100 : 25 + rnd(76);
            for (i = 0; i < NUM_M; i = i + 1) m_rdy[i]  = (t == 0) ? 100 : 25 + rnd(76);
            run_all(PM_RANDOM, N_RANDOM);
            compare_counters("T7");
            $display("    round %0d done", t);
        end
        set_all_ready(100, 100);

        //----------------------------------------------------------------------
        repeat (30) @(posedge clk);
        check(s_bvalid == {NUM_M{1'b0}}, "idle: stray BVALID");
        check(s_rvalid == {NUM_M{1'b0}}, "idle: stray RVALID");
        check(m_awvalid == {NUM_S{1'b0}}, "idle: stray AWVALID at a slave");
        check(m_arvalid == {NUM_S{1'b0}}, "idle: stray ARVALID at a slave");
        if (errors == 0) $display("TB RESULT: PASS");
        else             $display("TB RESULT: FAIL (%0d errors)", errors);
        $finish;
    end

    initial begin
        repeat (30000000) @(posedge clk);
        $display("TB RESULT: FAIL (global timeout)");
        $finish;
    end

endmodule
