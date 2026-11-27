//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_axi_xbar.v
//  Module      : nexa_axi_xbar
//  Description : Parameterised AXI4 crossbar with sparse connectivity,
//                registered round-robin grants and a built-in DECERR slave.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.1
//  Notes       : - s_* ports face the masters, m_* ports face the slaves.
//                - A slave is locked to one master until its B / R-last
//                  response completes, so no ID extension is needed.
//                - One write and one read in flight per master.
//                - INCR bursts only. No WRAP, exclusive, lock, cache, qos.
//                - Master/slave index = field position in the flat vectors.
//                - Put register slices at the macro boundary (see skid).
//------------------------------------------------------------------------------
`timescale 1ns/1ps
`include "nexa_addr_map.vh"

module nexa_axi_xbar #(
    parameter NUM_M  = `NEXA_AXI_NUM_M,
    parameter NUM_S  = `NEXA_AXI_NUM_S,
    parameter ADDR_W = 32,
    parameter DATA_W = 32,
    parameter ID_W   = 4,
    // tables come from nexa_addr_map.vh (slave order = `NEXA_S_*)
    parameter [NUM_S*ADDR_W-1:0] SLV_BASE = `NEXA_AXI_SLV_BASE,
    parameter [NUM_S*ADDR_W-1:0] SLV_MASK = `NEXA_AXI_SLV_MASK,
    // CONN[m*NUM_S+s] = master m may reach slave s (rows: see `NEXA_CONN_*)
    parameter [NUM_M*NUM_S-1:0]  CONN     = `NEXA_AXI_CONN

) (
    input  wire                         clk,
    input  wire                         rst_n,

    // ================= master-facing ports =================
    input  wire [NUM_M*ID_W-1:0]        s_awid,
    input  wire [NUM_M*ADDR_W-1:0]      s_awaddr,
    input  wire [NUM_M*8-1:0]           s_awlen,
    input  wire [NUM_M*3-1:0]           s_awsize,
    input  wire [NUM_M*2-1:0]           s_awburst,
    input  wire [NUM_M-1:0]             s_awvalid,
    output reg  [NUM_M-1:0]             s_awready,

    input  wire [NUM_M*DATA_W-1:0]      s_wdata,
    input  wire [NUM_M*(DATA_W/8)-1:0]  s_wstrb,
    input  wire [NUM_M-1:0]             s_wlast,
    input  wire [NUM_M-1:0]             s_wvalid,
    output reg  [NUM_M-1:0]             s_wready,

    output reg  [NUM_M*ID_W-1:0]        s_bid,
    output reg  [NUM_M*2-1:0]           s_bresp,
    output reg  [NUM_M-1:0]             s_bvalid,
    input  wire [NUM_M-1:0]             s_bready,

    input  wire [NUM_M*ID_W-1:0]        s_arid,
    input  wire [NUM_M*ADDR_W-1:0]      s_araddr,
    input  wire [NUM_M*8-1:0]           s_arlen,
    input  wire [NUM_M*3-1:0]           s_arsize,
    input  wire [NUM_M*2-1:0]           s_arburst,
    input  wire [NUM_M-1:0]             s_arvalid,
    output reg  [NUM_M-1:0]             s_arready,

    output reg  [NUM_M*ID_W-1:0]        s_rid,
    output reg  [NUM_M*DATA_W-1:0]      s_rdata,
    output reg  [NUM_M*2-1:0]           s_rresp,
    output reg  [NUM_M-1:0]             s_rlast,
    output reg  [NUM_M-1:0]             s_rvalid,
    input  wire [NUM_M-1:0]             s_rready,

    // ================= slave-facing ports =================
    output wire [NUM_S*ID_W-1:0]        m_awid,
    output wire [NUM_S*ADDR_W-1:0]      m_awaddr,
    output wire [NUM_S*8-1:0]           m_awlen,
    output wire [NUM_S*3-1:0]           m_awsize,
    output wire [NUM_S*2-1:0]           m_awburst,
    output wire [NUM_S-1:0]             m_awvalid,
    input  wire [NUM_S-1:0]             m_awready,

    output wire [NUM_S*DATA_W-1:0]      m_wdata,
    output wire [NUM_S*(DATA_W/8)-1:0]  m_wstrb,
    output wire [NUM_S-1:0]             m_wlast,
    output wire [NUM_S-1:0]             m_wvalid,
    input  wire [NUM_S-1:0]             m_wready,

    input  wire [NUM_S*ID_W-1:0]        m_bid,
    input  wire [NUM_S*2-1:0]           m_bresp,
    input  wire [NUM_S-1:0]             m_bvalid,
    output wire [NUM_S-1:0]             m_bready,

    output wire [NUM_S*ID_W-1:0]        m_arid,
    output wire [NUM_S*ADDR_W-1:0]      m_araddr,
    output wire [NUM_S*8-1:0]           m_arlen,
    output wire [NUM_S*3-1:0]           m_arsize,
    output wire [NUM_S*2-1:0]           m_arburst,
    output wire [NUM_S-1:0]             m_arvalid,
    input  wire [NUM_S-1:0]             m_arready,

    input  wire [NUM_S*ID_W-1:0]        m_rid,
    input  wire [NUM_S*DATA_W-1:0]      m_rdata,
    input  wire [NUM_S*2-1:0]           m_rresp,
    input  wire [NUM_S-1:0]             m_rlast,
    input  wire [NUM_S-1:0]             m_rvalid,
    output wire [NUM_S-1:0]             m_rready
);

    localparam NS1 = NUM_S + 1;          // slot NUM_S = internal error slave
    localparam SW  = DATA_W / 8;

    wire [NUM_S*ADDR_W-1:0] base_w = SLV_BASE;
    wire [NUM_S*ADDR_W-1:0] mask_w = SLV_MASK;
    wire [NUM_M*NUM_S-1:0]  conn_w = CONN;

    // ------------------------------------------------------------------
    // Internal slave-side buses (NS1 slots: external slaves + error slave)
    // ------------------------------------------------------------------
    reg  [NS1*ID_W-1:0]    x_awid;
    reg  [NS1*ADDR_W-1:0]  x_awaddr;
    reg  [NS1*8-1:0]       x_awlen;
    reg  [NS1*3-1:0]       x_awsize;
    reg  [NS1*2-1:0]       x_awburst;
    reg  [NS1-1:0]         x_awvalid;
    wire [NS1-1:0]         x_awready;
    reg  [NS1*DATA_W-1:0]  x_wdata;
    reg  [NS1*SW-1:0]      x_wstrb;
    reg  [NS1-1:0]         x_wlast;
    reg  [NS1-1:0]         x_wvalid;
    wire [NS1-1:0]         x_wready;
    wire [NS1*ID_W-1:0]    x_bid;
    wire [NS1*2-1:0]       x_bresp;
    wire [NS1-1:0]         x_bvalid;
    reg  [NS1-1:0]         x_bready;

    reg  [NS1*ID_W-1:0]    x_arid;
    reg  [NS1*ADDR_W-1:0]  x_araddr;
    reg  [NS1*8-1:0]       x_arlen;
    reg  [NS1*3-1:0]       x_arsize;
    reg  [NS1*2-1:0]       x_arburst;
    reg  [NS1-1:0]         x_arvalid;
    wire [NS1-1:0]         x_arready;
    wire [NS1*ID_W-1:0]    x_rid;
    wire [NS1*DATA_W-1:0]  x_rdata;
    wire [NS1*2-1:0]       x_rresp;
    wire [NS1-1:0]         x_rlast;
    wire [NS1-1:0]         x_rvalid;
    reg  [NS1-1:0]         x_rready;

    // external slave ports <-> internal buses
    assign m_awid    = x_awid   [NUM_S*ID_W-1:0];
    assign m_awaddr  = x_awaddr [NUM_S*ADDR_W-1:0];
    assign m_awlen   = x_awlen  [NUM_S*8-1:0];
    assign m_awsize  = x_awsize [NUM_S*3-1:0];
    assign m_awburst = x_awburst[NUM_S*2-1:0];
    assign m_awvalid = x_awvalid[NUM_S-1:0];
    assign m_wdata   = x_wdata  [NUM_S*DATA_W-1:0];
    assign m_wstrb   = x_wstrb  [NUM_S*SW-1:0];
    assign m_wlast   = x_wlast  [NUM_S-1:0];
    assign m_wvalid  = x_wvalid [NUM_S-1:0];
    assign m_bready  = x_bready [NUM_S-1:0];
    assign m_arid    = x_arid   [NUM_S*ID_W-1:0];
    assign m_araddr  = x_araddr [NUM_S*ADDR_W-1:0];
    assign m_arlen   = x_arlen  [NUM_S*8-1:0];
    assign m_arsize  = x_arsize [NUM_S*3-1:0];
    assign m_arburst = x_arburst[NUM_S*2-1:0];
    assign m_arvalid = x_arvalid[NUM_S-1:0];
    assign m_rready  = x_rready [NUM_S-1:0];

    // error slave (slot NUM_S)
    wire               err_awready, err_wready, err_bvalid;
    wire               err_arready, err_rvalid, err_rlast;
    wire [ID_W-1:0]    err_bid, err_rid;
    wire [1:0]         err_bresp, err_rresp;
    wire [DATA_W-1:0]  err_rdata;

    nexa_axi_err_slave #(.ID_W(ID_W), .DATA_W(DATA_W)) u_err (
        .clk(clk), .rst_n(rst_n),
        .awid   (x_awid[NUM_S*ID_W +: ID_W]),
        .awvalid(x_awvalid[NUM_S]),
        .awready(err_awready),
        .wvalid (x_wvalid[NUM_S]),
        .wlast  (x_wlast[NUM_S]),
        .wready (err_wready),
        .bid    (err_bid),
        .bresp  (err_bresp),
        .bvalid (err_bvalid),
        .bready (x_bready[NUM_S]),
        .arid   (x_arid[NUM_S*ID_W +: ID_W]),
        .arlen  (x_arlen[NUM_S*8 +: 8]),
        .arvalid(x_arvalid[NUM_S]),
        .arready(err_arready),
        .rid    (err_rid),
        .rdata  (err_rdata),
        .rresp  (err_rresp),
        .rlast  (err_rlast),
        .rvalid (err_rvalid),
        .rready (x_rready[NUM_S])
    );

    assign x_awready = {err_awready, m_awready};
    assign x_wready  = {err_wready,  m_wready};
    assign x_bid     = {err_bid,     m_bid};
    assign x_bresp   = {err_bresp,   m_bresp};
    assign x_bvalid  = {err_bvalid,  m_bvalid};
    assign x_arready = {err_arready, m_arready};
    assign x_rid     = {err_rid,     m_rid};
    assign x_rdata   = {err_rdata,   m_rdata};
    assign x_rresp   = {err_rresp,   m_rresp};
    assign x_rlast   = {err_rlast,   m_rlast};
    assign x_rvalid  = {err_rvalid,  m_rvalid};

    // ==================================================================
    //                            WRITE PATH
    // ==================================================================
    reg  [NS1-1:0]         wr_busy;
    reg  [NS1-1:0]         aw_done;
    reg  [NS1-1:0]         w_done;
    reg  [NS1*NUM_M-1:0]   wr_own;       // one-hot owner per slave
    reg  [NS1*NUM_M-1:0]   wr_mask;      // round-robin mask per slave

    reg  [NUM_M-1:0]       mw_busy;
    reg  [NUM_M*NS1-1:0]   aw_tgt;       // one-hot target per master
    reg  [NS1*NUM_M-1:0]   aw_req;
    reg  [NS1*NUM_M-1:0]   wr_gnt;

    integer                wm, ws;
    reg                    w_hit, w_hit_any, w_o;
    reg  [NUM_M-1:0]       w_req, w_reqm, w_pick;
    reg                    wa_v, ww_v, ww_l, wb_rdy;
    reg  [ID_W-1:0]        wa_id;
    reg  [ADDR_W-1:0]      wa_addr;
    reg  [7:0]             wa_len;
    reg  [2:0]             wa_size;
    reg  [1:0]             wa_burst;
    reg  [DATA_W-1:0]      ww_d;
    reg  [SW-1:0]          ww_s;
    reg                    wr_awr, wr_wr, wr_bv;
    reg  [ID_W-1:0]        wr_bid;
    reg  [1:0]             wr_bresp;

    always @* begin
        // master has a write in flight
        for (wm = 0; wm < NUM_M; wm = wm + 1) begin
            mw_busy[wm] = 1'b0;
            for (ws = 0; ws < NS1; ws = ws + 1)
                mw_busy[wm] = mw_busy[wm] | (wr_busy[ws] & wr_own[ws*NUM_M+wm]);
        end

        // address decode (sparse connectivity, miss -> error slot)
        for (wm = 0; wm < NUM_M; wm = wm + 1) begin
            w_hit_any = 1'b0;
            for (ws = 0; ws < NUM_S; ws = ws + 1) begin
                w_hit = conn_w[wm*NUM_S+ws] &
                        ((s_awaddr[wm*ADDR_W +: ADDR_W] & mask_w[ws*ADDR_W +: ADDR_W])
                         == base_w[ws*ADDR_W +: ADDR_W]);
                aw_tgt[wm*NS1+ws] = w_hit;
                w_hit_any = w_hit_any | w_hit;
            end
            aw_tgt[wm*NS1+NUM_S] = ~w_hit_any;
        end

        // requests + round-robin pick per slave
        for (ws = 0; ws < NS1; ws = ws + 1) begin
            for (wm = 0; wm < NUM_M; wm = wm + 1)
                aw_req[ws*NUM_M+wm] = s_awvalid[wm] & aw_tgt[wm*NS1+ws] & ~mw_busy[wm];
            w_req  = aw_req[ws*NUM_M +: NUM_M];
            w_reqm = w_req & wr_mask[ws*NUM_M +: NUM_M];
            w_pick = (|w_reqm) ? (w_reqm & (~w_reqm + 1'b1))
                               : (w_req  & (~w_req  + 1'b1));
            wr_gnt[ws*NUM_M +: NUM_M] = w_pick & {NUM_M{~wr_busy[ws]}};
        end

        // slave-side muxing (AND-OR on one-hot owner)
        for (ws = 0; ws < NS1; ws = ws + 1) begin
            wa_v = 1'b0; wa_id = {ID_W{1'b0}}; wa_addr = {ADDR_W{1'b0}};
            wa_len = 8'd0; wa_size = 3'd0; wa_burst = 2'd0;
            ww_v = 1'b0; ww_l = 1'b0; ww_d = {DATA_W{1'b0}}; ww_s = {SW{1'b0}};
            wb_rdy = 1'b0;
            for (wm = 0; wm < NUM_M; wm = wm + 1) begin
                w_o      = wr_own[ws*NUM_M+wm];
                wa_v     = wa_v     | (w_o & s_awvalid[wm]);
                wa_id    = wa_id    | (s_awid   [wm*ID_W   +: ID_W]   & {ID_W{w_o}});
                wa_addr  = wa_addr  | (s_awaddr [wm*ADDR_W +: ADDR_W] & {ADDR_W{w_o}});
                wa_len   = wa_len   | (s_awlen  [wm*8      +: 8]      & {8{w_o}});
                wa_size  = wa_size  | (s_awsize [wm*3      +: 3]      & {3{w_o}});
                wa_burst = wa_burst | (s_awburst[wm*2      +: 2]      & {2{w_o}});
                ww_v     = ww_v     | (w_o & s_wvalid[wm]);
                ww_l     = ww_l     | (w_o & s_wlast[wm]);
                ww_d     = ww_d     | (s_wdata[wm*DATA_W +: DATA_W]    & {DATA_W{w_o}});
                ww_s     = ww_s     | (s_wstrb[wm*SW     +: SW]        & {SW{w_o}});
                wb_rdy   = wb_rdy   | (w_o & s_bready[wm]);
            end
            x_awvalid[ws]                  = wr_busy[ws] & ~aw_done[ws] & wa_v;
            x_awid   [ws*ID_W   +: ID_W]   = wa_id;
            x_awaddr [ws*ADDR_W +: ADDR_W] = wa_addr;
            x_awlen  [ws*8      +: 8]      = wa_len;
            x_awsize [ws*3      +: 3]      = wa_size;
            x_awburst[ws*2      +: 2]      = wa_burst;
            x_wvalid [ws]                  = wr_busy[ws] & ~w_done[ws] & ww_v;
            x_wlast  [ws]                  = ww_l;
            x_wdata  [ws*DATA_W +: DATA_W] = ww_d;
            x_wstrb  [ws*SW     +: SW]     = ww_s;
            x_bready [ws]                  = wr_busy[ws] & wb_rdy;
        end

        // master-side muxing of ready / response
        for (wm = 0; wm < NUM_M; wm = wm + 1) begin
            wr_awr = 1'b0; wr_wr = 1'b0; wr_bv = 1'b0;
            wr_bid = {ID_W{1'b0}}; wr_bresp = 2'b00;
            for (ws = 0; ws < NS1; ws = ws + 1) begin
                w_o      = wr_own[ws*NUM_M+wm] & wr_busy[ws];
                wr_awr   = wr_awr  | (w_o & ~aw_done[ws] & x_awready[ws]);
                wr_wr    = wr_wr   | (w_o & ~w_done[ws]  & x_wready[ws]);
                wr_bv    = wr_bv   | (w_o & x_bvalid[ws]);
                wr_bid   = wr_bid  | (x_bid  [ws*ID_W +: ID_W] & {ID_W{w_o}});
                wr_bresp = wr_bresp| (x_bresp[ws*2    +: 2]    & {2{w_o}});
            end
            s_awready[wm]              = wr_awr;
            s_wready [wm]              = wr_wr;
            s_bvalid [wm]              = wr_bv;
            s_bid    [wm*ID_W +: ID_W] = wr_bid;
            s_bresp  [wm*2    +: 2]    = wr_bresp;
        end
    end

    integer wq;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_busy <= {NS1{1'b0}};
            aw_done <= {NS1{1'b0}};
            w_done  <= {NS1{1'b0}};
            wr_own  <= {(NS1*NUM_M){1'b0}};
            wr_mask <= {(NS1*NUM_M){1'b1}};
        end else begin
            for (wq = 0; wq < NS1; wq = wq + 1) begin
                if (!wr_busy[wq]) begin
                    if (|wr_gnt[wq*NUM_M +: NUM_M]) begin
                        wr_busy[wq] <= 1'b1;
                        wr_own [wq*NUM_M +: NUM_M] <= wr_gnt[wq*NUM_M +: NUM_M];
                        wr_mask[wq*NUM_M +: NUM_M] <=
                            ~(wr_gnt[wq*NUM_M +: NUM_M] |
                             (wr_gnt[wq*NUM_M +: NUM_M] - 1'b1));
                    end
                end else begin
                    if (x_awvalid[wq] & x_awready[wq])
                        aw_done[wq] <= 1'b1;
                    if (x_wvalid[wq] & x_wready[wq] & x_wlast[wq])
                        w_done[wq]  <= 1'b1;
                    if (x_bvalid[wq] & x_bready[wq]) begin
                        wr_busy[wq] <= 1'b0;
                        aw_done[wq] <= 1'b0;
                        w_done [wq] <= 1'b0;
                        wr_own [wq*NUM_M +: NUM_M] <= {NUM_M{1'b0}};
                    end
                end
            end
        end
    end

    // ==================================================================
    //                             READ PATH
    // ==================================================================
    reg  [NS1-1:0]         rd_busy;
    reg  [NS1-1:0]         ar_done;
    reg  [NS1*NUM_M-1:0]   rd_own;
    reg  [NS1*NUM_M-1:0]   rd_mask;

    reg  [NUM_M-1:0]       mr_busy;
    reg  [NUM_M*NS1-1:0]   ar_tgt;
    reg  [NS1*NUM_M-1:0]   ar_req;
    reg  [NS1*NUM_M-1:0]   rd_gnt;

    integer                rm, rs;
    reg                    r_hit, r_hit_any, r_o;
    reg  [NUM_M-1:0]       r_req, r_reqm, r_pick;
    reg                    ra_v, rr_rdy;
    reg  [ID_W-1:0]        ra_id;
    reg  [ADDR_W-1:0]      ra_addr;
    reg  [7:0]             ra_len;
    reg  [2:0]             ra_size;
    reg  [1:0]             ra_burst;
    reg                    rd_arr, rd_rv, rd_rl;
    reg  [ID_W-1:0]        rd_rid;
    reg  [DATA_W-1:0]      rd_rd;
    reg  [1:0]             rd_rresp;

    always @* begin
        for (rm = 0; rm < NUM_M; rm = rm + 1) begin
            mr_busy[rm] = 1'b0;
            for (rs = 0; rs < NS1; rs = rs + 1)
                mr_busy[rm] = mr_busy[rm] | (rd_busy[rs] & rd_own[rs*NUM_M+rm]);
        end

        for (rm = 0; rm < NUM_M; rm = rm + 1) begin
            r_hit_any = 1'b0;
            for (rs = 0; rs < NUM_S; rs = rs + 1) begin
                r_hit = conn_w[rm*NUM_S+rs] &
                        ((s_araddr[rm*ADDR_W +: ADDR_W] & mask_w[rs*ADDR_W +: ADDR_W])
                         == base_w[rs*ADDR_W +: ADDR_W]);
                ar_tgt[rm*NS1+rs] = r_hit;
                r_hit_any = r_hit_any | r_hit;
            end
            ar_tgt[rm*NS1+NUM_S] = ~r_hit_any;
        end

        for (rs = 0; rs < NS1; rs = rs + 1) begin
            for (rm = 0; rm < NUM_M; rm = rm + 1)
                ar_req[rs*NUM_M+rm] = s_arvalid[rm] & ar_tgt[rm*NS1+rs] & ~mr_busy[rm];
            r_req  = ar_req[rs*NUM_M +: NUM_M];
            r_reqm = r_req & rd_mask[rs*NUM_M +: NUM_M];
            r_pick = (|r_reqm) ? (r_reqm & (~r_reqm + 1'b1))
                               : (r_req  & (~r_req  + 1'b1));
            rd_gnt[rs*NUM_M +: NUM_M] = r_pick & {NUM_M{~rd_busy[rs]}};
        end

        for (rs = 0; rs < NS1; rs = rs + 1) begin
            ra_v = 1'b0; ra_id = {ID_W{1'b0}}; ra_addr = {ADDR_W{1'b0}};
            ra_len = 8'd0; ra_size = 3'd0; ra_burst = 2'd0; rr_rdy = 1'b0;
            for (rm = 0; rm < NUM_M; rm = rm + 1) begin
                r_o      = rd_own[rs*NUM_M+rm];
                ra_v     = ra_v     | (r_o & s_arvalid[rm]);
                ra_id    = ra_id    | (s_arid   [rm*ID_W   +: ID_W]   & {ID_W{r_o}});
                ra_addr  = ra_addr  | (s_araddr [rm*ADDR_W +: ADDR_W] & {ADDR_W{r_o}});
                ra_len   = ra_len   | (s_arlen  [rm*8      +: 8]      & {8{r_o}});
                ra_size  = ra_size  | (s_arsize [rm*3      +: 3]      & {3{r_o}});
                ra_burst = ra_burst | (s_arburst[rm*2      +: 2]      & {2{r_o}});
                rr_rdy   = rr_rdy   | (r_o & s_rready[rm]);
            end
            x_arvalid[rs]                  = rd_busy[rs] & ~ar_done[rs] & ra_v;
            x_arid   [rs*ID_W   +: ID_W]   = ra_id;
            x_araddr [rs*ADDR_W +: ADDR_W] = ra_addr;
            x_arlen  [rs*8      +: 8]      = ra_len;
            x_arsize [rs*3      +: 3]      = ra_size;
            x_arburst[rs*2      +: 2]      = ra_burst;
            x_rready [rs]                  = rd_busy[rs] & rr_rdy;
        end

        for (rm = 0; rm < NUM_M; rm = rm + 1) begin
            rd_arr = 1'b0; rd_rv = 1'b0; rd_rl = 1'b0;
            rd_rid = {ID_W{1'b0}}; rd_rd = {DATA_W{1'b0}}; rd_rresp = 2'b00;
            for (rs = 0; rs < NS1; rs = rs + 1) begin
                r_o      = rd_own[rs*NUM_M+rm] & rd_busy[rs];
                rd_arr   = rd_arr  | (r_o & ~ar_done[rs] & x_arready[rs]);
                rd_rv    = rd_rv   | (r_o & x_rvalid[rs]);
                rd_rl    = rd_rl   | (r_o & x_rlast[rs]);
                rd_rid   = rd_rid  | (x_rid  [rs*ID_W   +: ID_W]   & {ID_W{r_o}});
                rd_rd    = rd_rd   | (x_rdata[rs*DATA_W +: DATA_W] & {DATA_W{r_o}});
                rd_rresp = rd_rresp| (x_rresp[rs*2      +: 2]      & {2{r_o}});
            end
            s_arready[rm]                  = rd_arr;
            s_rvalid [rm]                  = rd_rv;
            s_rlast  [rm]                  = rd_rl;
            s_rid    [rm*ID_W   +: ID_W]   = rd_rid;
            s_rdata  [rm*DATA_W +: DATA_W] = rd_rd;
            s_rresp  [rm*2      +: 2]      = rd_rresp;
        end
    end

    integer rq;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_busy <= {NS1{1'b0}};
            ar_done <= {NS1{1'b0}};
            rd_own  <= {(NS1*NUM_M){1'b0}};
            rd_mask <= {(NS1*NUM_M){1'b1}};
        end else begin
            for (rq = 0; rq < NS1; rq = rq + 1) begin
                if (!rd_busy[rq]) begin
                    if (|rd_gnt[rq*NUM_M +: NUM_M]) begin
                        rd_busy[rq] <= 1'b1;
                        rd_own [rq*NUM_M +: NUM_M] <= rd_gnt[rq*NUM_M +: NUM_M];
                        rd_mask[rq*NUM_M +: NUM_M] <=
                            ~(rd_gnt[rq*NUM_M +: NUM_M] |
                             (rd_gnt[rq*NUM_M +: NUM_M] - 1'b1));
                    end
                end else begin
                    if (x_arvalid[rq] & x_arready[rq])
                        ar_done[rq] <= 1'b1;
                    if (x_rvalid[rq] & x_rready[rq] & x_rlast[rq]) begin
                        rd_busy[rq] <= 1'b0;
                        ar_done[rq] <= 1'b0;
                        rd_own [rq*NUM_M +: NUM_M] <= {NUM_M{1'b0}};
                    end
                end
            end
        end
    end

endmodule
