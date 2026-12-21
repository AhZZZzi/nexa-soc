//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_sdram.v
//  Module      : nexa_sdram
//  Description : Portable, vendor-independent AXI4 External SDRAM Controller
//                (AXI slave NEXA_S_DDR = 6, base 0x8000_0000).
//                Supports single-data-rate (SDR) external SDRAM devices across
//                Intel/Altera (DE10-Standard IS42S16320F), Xilinx, Lattice, and
//                OpenLane ASIC flows with zero vendor primitives or internal
//                tri-state buffers (explicit split sdram_dq_i/o/oe_o).
//  Clock/Reset : clk / rst_n (async assert, active-low, single clock domain)
//  Version     : 1.0
//  Parameters  :
//    ADDR_W / DATA_W / ID_W : AXI4 port widths (DATA_W = 32)
//    DQ_W                   : External SDRAM data width (16 or 32)
//    BA_W / ROW_W / COL_W   : SDRAM geometry (default 2, 13, 10 -> 64 MB)
//    CAS_LAT                : CAS latency in cycles (2 or 3)
//    INIT_WAIT_CYCLES       : Power-up NOP wait before PRE_ALL (10000 = 200us@50MHz)
//    T_REF_CYCLES           : Auto-refresh interval in clk cycles
//    T_RP / T_RCD / T_RFC / T_MRD / T_WR : JEDEC timing in clk cycles (>=1)
//    CHECK_RANGE / WINDOW_BITS : SLVERR if beat exceeds physical SDRAM size
//  Notes       :
//    - Pure IEEE 1364-2001 Verilog, ASIC (OpenLane) & FPGA portable.
//    - All external SDRAM command/address/data outputs come straight from FFs.
//    - Uses BL=1 (burst length 1) with back-to-back row-open column access
//      inside AXI INCR bursts, closing rows cleanly between transactions so
//      periodic AUTO_REFRESH never collides with open banks.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_sdram #(
    parameter ADDR_W           = 32,
    parameter DATA_W           = 32,
    parameter ID_W             = 4,
    parameter DQ_W             = 16,         // 16 or 32
    parameter BA_W             = 2,          // bank bits (default 4 banks)
    parameter ROW_W            = 13,         // row address bits
    parameter COL_W            = 10,         // column address bits
    parameter CAS_LAT          = 2,          // 2 or 3
    parameter INIT_WAIT_CYCLES = 10000,      // power-up delay (override small for sim)
    parameter T_REF_CYCLES     = 390,        // refresh interval (~7.8us @ 50MHz)
    parameter T_RP             = 2,          // PRECHARGE -> ACT/REF cycles
    parameter T_RCD            = 2,          // ACTIVATE -> RD/WR cycles
    parameter T_RFC            = 4,          // AUTO_REFRESH cycles
    parameter T_MRD            = 2,          // LOAD_MODE -> ACT/REF cycles
    parameter T_WR             = 2,          // WRITE recovery before PRECHARGE
    parameter CHECK_RANGE      = 1,
    parameter WINDOW_BITS      = 30,         // 1 GB AXI window (0x8000_0000..0xBFFF_FFFF)
    parameter SDR_AW           = (ROW_W > 11) ? ROW_W : 11
) (
    input  wire                        clk,
    input  wire                        rst_n,

    // ---------------- AXI4 Full Slave ----------------
    input  wire [ID_W-1:0]             s_awid,
    input  wire [ADDR_W-1:0]           s_awaddr,
    input  wire [7:0]                  s_awlen,
    input  wire [2:0]                  s_awsize,
    input  wire                        s_awvalid,
    output wire                        s_awready,

    input  wire [DATA_W-1:0]           s_wdata,
    input  wire [(DATA_W/8)-1:0]       s_wstrb,
    input  wire                        s_wlast,
    input  wire                        s_wvalid,
    output wire                        s_wready,

    output wire [ID_W-1:0]             s_bid,
    output wire [1:0]                  s_bresp,
    output wire                        s_bvalid,
    input  wire                        s_bready,

    input  wire [ID_W-1:0]             s_arid,
    input  wire [ADDR_W-1:0]           s_araddr,
    input  wire [7:0]                  s_arlen,
    input  wire [2:0]                  s_arsize,
    input  wire                        s_arvalid,
    output wire                        s_arready,

    output wire [ID_W-1:0]             s_rid,
    output wire [DATA_W-1:0]           s_rdata,
    output wire [1:0]                  s_rresp,
    output wire                        s_rlast,
    output wire                        s_rvalid,
    input  wire                        s_rready,

    // ---------------- External SDR SDRAM Pins (split DQ, all FF outputs) ----
    output reg                         sdram_cke_o,
    output reg                         sdram_cs_n_o,
    output reg                         sdram_ras_n_o,
    output reg                         sdram_cas_n_o,
    output reg                         sdram_we_n_o,
    output reg  [BA_W-1:0]             sdram_ba_o,
    output reg  [SDR_AW-1:0]           sdram_addr_o,
    output reg  [(DQ_W/8)-1:0]         sdram_dqm_o,
    input  wire [DQ_W-1:0]             sdram_dq_i,
    output reg  [DQ_W-1:0]             sdram_dq_o,
    output reg                         sdram_dq_oe_o,

    output wire                        init_done_o,
    output wire                        busy_o
);

    localparam integer SUB_BEATS  = (DQ_W == 32) ? 1 : 2;
    localparam integer SUB_SH     = (DQ_W == 32) ? 2 : 1;
    localparam integer DQ_BYTES   = DQ_W / 8;
    localparam integer PHYS_BITS  = SUB_SH + COL_W + BA_W + ROW_W;
    localparam integer CL_CLMP    = (CAS_LAT <= 2) ? 2 : 3;

    localparam [ADDR_W-1:0] ONE       = {{(ADDR_W-1){1'b0}}, 1'b1};
    localparam [ADDR_W-1:0] WIN_MASK  = (WINDOW_BITS >= ADDR_W) ? {ADDR_W{1'b1}}
                                      : ((ONE << WINDOW_BITS) - ONE);
    localparam [ADDR_W-1:0] PHY_MASK  = (PHYS_BITS >= ADDR_W)   ? {ADDR_W{1'b1}}
                                      : ((ONE << PHYS_BITS) - ONE);
    localparam [ADDR_W-1:0] OOB_MASK  = WIN_MASK & ~PHY_MASK;

    // SDRAM command encoding {cs_n, ras_n, cas_n, we_n}
    localparam [3:0] CMD_NOP  = 4'b0111,
                     CMD_ACT  = 4'b0011,
                     CMD_READ = 4'b0101,
                     CMD_WR   = 4'b0100,
                     CMD_PRE  = 4'b0010,
                     CMD_REF  = 4'b0001,
                     CMD_MRS  = 4'b0000;

    // Mode register: BL=1 (3'b000), seq (0), CL=2 or 3, burst write (0)
    localparam [2:0] MR_CL    = CL_CLMP[2:0];
    localparam [SDR_AW-1:0] MODE_REG = {{(SDR_AW-7){1'b0}}, MR_CL, 4'b0000};

    // Wait cycles helper macro-style localparams (command takes 1 cycle + wait_q cycles)
    localparam [15:0] W_INIT  = (INIT_WAIT_CYCLES > 1) ? (INIT_WAIT_CYCLES - 1) : 0;
    localparam [15:0] W_RP    = (T_RP  > 1) ? (T_RP  - 1) : 0;
    localparam [15:0] W_RCD   = (T_RCD > 1) ? (T_RCD - 1) : 0;
    localparam [15:0] W_RFC   = (T_RFC > 1) ? (T_RFC - 1) : 0;
    localparam [15:0] W_MRD   = (T_MRD > 1) ? (T_MRD - 1) : 0;
    localparam [15:0] W_WR    = (T_WR  > 1) ? (T_WR  - 1) : 0;
    localparam integer REF_W  = (T_REF_CYCLES > 4095) ? 16 : 12;
    localparam integer W_REF_I = (T_REF_CYCLES > 1) ? (T_REF_CYCLES - 1) : 0;
    localparam [REF_W-1:0] W_REF = W_REF_I[REF_W-1:0];
    // Helper for CAS read latency wait cycles
    localparam integer CL_WAIT_I = CL_CLMP - SUB_BEATS + 1;
    localparam [15:0]  W_CAS     = (CL_WAIT_I > 0) ? CL_WAIT_I[15:0] : 16'd0;

    //==========================================================================
    // FSM States
    //==========================================================================
    localparam [4:0] S_INIT_WAIT = 5'd0,
                     S_INIT_PRE  = 5'd1,
                     S_INIT_REF1 = 5'd2,
                     S_INIT_REF2 = 5'd3,
                     S_INIT_MRS  = 5'd4,
                     S_WAIT      = 5'd5,
                     S_IDLE      = 5'd6,
                     S_REF       = 5'd7,
                     S_ACT       = 5'd8,
                     S_WR_CAP    = 5'd9,
                     S_WR_DRV    = 5'd10,
                     S_WR_REC    = 5'd11,
                     S_WRESP     = 5'd12,
                     S_RD_CMD    = 5'd13,
                     S_RD_CAS    = 5'd14,
                     S_RD_CAP    = 5'd15,
                     S_RRESP     = 5'd16,
                     S_PRE       = 5'd17;

    reg [4:0] st_q, next_after_wait_q;
    reg [15:0] wait_q;
    reg [REF_W-1:0] ref_tmr_q;
    reg        ref_pend_q;
    reg        init_done_q, row_open_q, is_wr_q, last_wr_q, rd_more_q;
    reg        sub_q, wlast_q, werr_q, rerr_q;

    reg [ID_W-1:0]         id_q;
    reg [ADDR_W-1:0]       addr_q;
    reg [7:0]              cnt_q;
    reg [2:0]              size_q;
    reg [DATA_W-1:0]       data_q;
    reg [(DATA_W/8)-1:0]   strb_q;

    // Address decomposition for current beat
    wire [BA_W-1:0]  cur_bank_w = addr_q[SUB_SH + COL_W +: BA_W];
    wire [ROW_W-1:0] cur_row_w  = addr_q[SUB_SH + COL_W + BA_W +: ROW_W];
    wire [COL_W-1:0] cur_col_w  = (SUB_BEATS == 2)
                                ? {addr_q[SUB_SH + 1 +: COL_W - 1], sub_q}
                                : addr_q[SUB_SH +: COL_W];

    // Next AXI beat address & bank/row comparison
    wire [ADDR_W-1:0] incr_w      = {{(ADDR_W-1){1'b0}}, 1'b1} << size_q;
    wire [ADDR_W-1:0] next_addr_w = (addr_q & ~(incr_w - ONE)) + incr_w;
    wire [BA_W-1:0]   nxt_bank_w  = next_addr_w[SUB_SH + COL_W +: BA_W];
    wire [ROW_W-1:0]  nxt_row_w   = next_addr_w[SUB_SH + COL_W + BA_W +: ROW_W];

    wire cur_oob_w = (CHECK_RANGE != 0) && ((addr_q & OOB_MASK) != {ADDR_W{1'b0}});
    wire nxt_oob_w = (CHECK_RANGE != 0) && ((next_addr_w & OOB_MASK) != {ADDR_W{1'b0}});
    wire same_row_nxt_w = !nxt_oob_w && (nxt_bank_w == cur_bank_w) && (nxt_row_w == cur_row_w);

    // Format SDRAM A[SDR_AW-1:0] for column commands (A[10] = 0 for no auto-precharge)
    function [SDR_AW-1:0] fmt_col_addr;
        input [COL_W-1:0] c;
        integer b;
        begin
            fmt_col_addr = {SDR_AW{1'b0}};
            for (b = 0; b < COL_W; b = b + 1) begin
                if (b < 10)
                    fmt_col_addr[b] = c[b];
                else if ((b + 1) < SDR_AW)
                    fmt_col_addr[b + 1] = c[b];
            end
            fmt_col_addr[10] = 1'b0;
        end
    endfunction

    function [SDR_AW-1:0] fmt_row_addr;
        input [ROW_W-1:0] r;
        begin
            fmt_row_addr = {{(SDR_AW-ROW_W){1'b0}}, r};
        end
    endfunction

    // Precharge-all constant with A10 = 1
    localparam [SDR_AW-1:0] PRE_ALL_ADDR = ({{(SDR_AW-1){1'b0}}, 1'b1} << 10);

    // AXI arbitration & outputs (zero combinational loop)
    wire pick_wr = s_awvalid & (~s_arvalid | ~last_wr_q);
    wire pick_rd = s_arvalid & ~pick_wr;

    assign s_awready = (st_q == S_IDLE) && !ref_pend_q && pick_wr;
    assign s_arready = (st_q == S_IDLE) && !ref_pend_q && pick_rd;
    assign s_wready  = (st_q == S_WR_CAP);
    assign s_bvalid  = (st_q == S_WRESP);
    assign s_bid     = id_q;
    assign s_bresp   = werr_q ? 2'b10 : 2'b00;

    assign s_rvalid  = (st_q == S_RRESP);
    assign s_rid     = id_q;
    assign s_rdata   = rerr_q ? {DATA_W{1'b0}} : data_q;
    assign s_rresp   = rerr_q ? 2'b10 : 2'b00;
    assign s_rlast   = (cnt_q == 8'd0);

    assign init_done_o = init_done_q;
    assign busy_o      = (st_q != S_IDLE);

    // Helper for sub-beat write data & DQM (width-safe via generate)
    wire [DQ_W-1:0]     cur_wdata_w;
    wire [DQ_BYTES-1:0] cur_dqm_w;
    generate
        if (SUB_BEATS == 2) begin : g_w16
            assign cur_wdata_w = sub_q ? data_q[DQ_W +: DQ_W] : data_q[0 +: DQ_W];
            assign cur_dqm_w   = ~(sub_q ? strb_q[DQ_BYTES +: DQ_BYTES] : strb_q[0 +: DQ_BYTES]);
        end else begin : g_w32
            assign cur_wdata_w = data_q[0 +: DQ_W];
            assign cur_dqm_w   = ~strb_q[0 +: DQ_BYTES];
        end
    endgenerate

    //==========================================================================
    // Main FSM & Control (async reset)
    //==========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st_q              <= S_INIT_WAIT;
            next_after_wait_q <= S_INIT_PRE;
            wait_q            <= W_INIT;
            ref_tmr_q         <= W_REF;
            ref_pend_q        <= 1'b0;
            init_done_q       <= 1'b0;
            row_open_q        <= 1'b0;
            is_wr_q           <= 1'b0;
            last_wr_q         <= 1'b0;
            rd_more_q         <= 1'b0;
            sub_q             <= 1'b0;
            wlast_q           <= 1'b0;
            werr_q            <= 1'b0;
            rerr_q            <= 1'b0;

            sdram_cke_o       <= 1'b0;
            {sdram_cs_n_o, sdram_ras_n_o, sdram_cas_n_o, sdram_we_n_o} <= CMD_NOP;
            sdram_ba_o        <= {BA_W{1'b0}};
            sdram_addr_o      <= {SDR_AW{1'b0}};
            sdram_dqm_o       <= {DQ_BYTES{1'b1}};
            sdram_dq_oe_o     <= 1'b0;
        end else begin
            // Default: NOP command, DQ hi-Z, unmasked during read
            {sdram_cs_n_o, sdram_ras_n_o, sdram_cas_n_o, sdram_we_n_o} <= CMD_NOP;
            sdram_dq_oe_o <= 1'b0;
            sdram_dqm_o   <= {DQ_BYTES{1'b0}};
            sdram_cke_o   <= 1'b1;

            // Periodic refresh timer (runs once init completes)
            if (init_done_q) begin
                if (ref_tmr_q == {REF_W{1'b0}}) begin
                    ref_tmr_q  <= W_REF;
                    ref_pend_q <= 1'b1;
                end else begin
                    ref_tmr_q <= ref_tmr_q - {{(REF_W-1){1'b0}}, 1'b1};
                end
            end

            case (st_q)
                // ---------------- Power-up JEDEC sequence ----------------
                S_INIT_WAIT: begin
                    sdram_dqm_o <= {DQ_BYTES{1'b1}};
                    if (wait_q == 16'd0) st_q <= S_INIT_PRE;
                    else                 wait_q <= wait_q - 16'd1;
                end

                S_INIT_PRE: begin
                    {sdram_cs_n_o, sdram_ras_n_o, sdram_cas_n_o, sdram_we_n_o} <= CMD_PRE;
                    sdram_addr_o      <= PRE_ALL_ADDR;
                    sdram_dqm_o       <= {DQ_BYTES{1'b1}};
                    wait_q            <= W_RP;
                    next_after_wait_q <= S_INIT_REF1;
                    st_q              <= (W_RP == 16'd0) ? S_INIT_REF1 : S_WAIT;
                end

                S_INIT_REF1: begin
                    {sdram_cs_n_o, sdram_ras_n_o, sdram_cas_n_o, sdram_we_n_o} <= CMD_REF;
                    sdram_dqm_o       <= {DQ_BYTES{1'b1}};
                    wait_q            <= W_RFC;
                    next_after_wait_q <= S_INIT_REF2;
                    st_q              <= (W_RFC == 16'd0) ? S_INIT_REF2 : S_WAIT;
                end

                S_INIT_REF2: begin
                    {sdram_cs_n_o, sdram_ras_n_o, sdram_cas_n_o, sdram_we_n_o} <= CMD_REF;
                    sdram_dqm_o       <= {DQ_BYTES{1'b1}};
                    wait_q            <= W_RFC;
                    next_after_wait_q <= S_INIT_MRS;
                    st_q              <= (W_RFC == 16'd0) ? S_INIT_MRS : S_WAIT;
                end

                S_INIT_MRS: begin
                    {sdram_cs_n_o, sdram_ras_n_o, sdram_cas_n_o, sdram_we_n_o} <= CMD_MRS;
                    sdram_ba_o        <= {BA_W{1'b0}};
                    sdram_addr_o      <= MODE_REG;
                    sdram_dqm_o       <= {DQ_BYTES{1'b1}};
                    wait_q            <= W_MRD;
                    next_after_wait_q <= S_IDLE;
                    if (W_MRD == 16'd0) init_done_q <= 1'b1;
                    st_q              <= (W_MRD == 16'd0) ? S_IDLE : S_WAIT;
                end

                S_WAIT: begin
                    if (wait_q <= 16'd1) begin
                        if (next_after_wait_q == S_IDLE) init_done_q <= 1'b1;
                        st_q <= next_after_wait_q;
                    end else begin
                        wait_q <= wait_q - 16'd1;
                    end
                end

                // ---------------- Idle & Refresh ----------------
                S_IDLE: begin
                    sub_q <= 1'b0;
                    if (ref_pend_q) begin
                        st_q <= S_REF;
                    end else if (s_awvalid && pick_wr) begin
                        last_wr_q <= 1'b1;
                        is_wr_q   <= 1'b1;
                        werr_q    <= 1'b0;
                        wlast_q   <= 1'b0;
                        if ((CHECK_RANGE != 0) && ((s_awaddr & OOB_MASK) != {ADDR_W{1'b0}})) begin
                            werr_q <= 1'b1;
                            st_q   <= S_WR_CAP;
                        end else begin
                            st_q   <= S_ACT;
                        end
                    end else if (s_arvalid && pick_rd) begin
                        last_wr_q <= 1'b0;
                        is_wr_q   <= 1'b0;
                        rerr_q    <= 1'b0;
                        if ((CHECK_RANGE != 0) && ((s_araddr & OOB_MASK) != {ADDR_W{1'b0}})) begin
                            rerr_q <= 1'b1;
                            st_q   <= S_RRESP;
                        end else begin
                            st_q   <= S_ACT;
                        end
                    end
                end

                S_REF: begin
                    {sdram_cs_n_o, sdram_ras_n_o, sdram_cas_n_o, sdram_we_n_o} <= CMD_REF;
                    ref_pend_q        <= 1'b0;
                    wait_q            <= W_RFC;
                    next_after_wait_q <= S_IDLE;
                    st_q              <= (W_RFC == 16'd0) ? S_IDLE : S_WAIT;
                end

                // ---------------- Row Activate ----------------
                S_ACT: begin
                    {sdram_cs_n_o, sdram_ras_n_o, sdram_cas_n_o, sdram_we_n_o} <= CMD_ACT;
                    sdram_ba_o        <= cur_bank_w;
                    sdram_addr_o      <= fmt_row_addr(cur_row_w);
                    row_open_q        <= 1'b1;
                    sub_q             <= 1'b0;
                    wait_q            <= W_RCD;
                    next_after_wait_q <= is_wr_q ? S_WR_CAP : S_RD_CMD;
                    st_q              <= (W_RCD == 16'd0) ? (is_wr_q ? S_WR_CAP : S_RD_CMD) : S_WAIT;
                end

                // ---------------- Write Path ----------------
                S_WR_CAP: begin
                    if (s_wvalid) begin
                        wlast_q <= s_wlast;
                        sub_q   <= 1'b0;
                        if (cur_oob_w) begin
                            werr_q <= 1'b1;
                            if (s_wlast) st_q <= row_open_q ? S_WR_REC : S_WRESP;
                        end else begin
                            st_q <= S_WR_DRV;
                        end
                    end
                end

                S_WR_DRV: begin
                    {sdram_cs_n_o, sdram_ras_n_o, sdram_cas_n_o, sdram_we_n_o} <= CMD_WR;
                    sdram_ba_o    <= cur_bank_w;
                    sdram_addr_o  <= fmt_col_addr(cur_col_w);
                    sdram_dqm_o   <= cur_dqm_w;
                    sdram_dq_oe_o <= 1'b1;
                    if ((SUB_BEATS == 2) && !sub_q) begin
                        sub_q <= 1'b1;
                    end else begin
                        sub_q <= 1'b0;
                        if (wlast_q) begin
                            wait_q <= W_WR;
                            st_q   <= (W_WR == 16'd0) ? S_PRE : S_WR_REC;
                        end else if (same_row_nxt_w) begin
                            st_q <= S_WR_CAP;
                        end else begin
                            // Next beat crosses row/bank or goes OOB: close current row after tWR
                            wait_q <= W_WR;
                            st_q   <= (W_WR == 16'd0) ? S_PRE : S_WR_REC;
                        end
                    end
                end

                S_WR_REC: begin
                    if (wait_q <= 16'd1) st_q <= S_PRE;
                    else                 wait_q <= wait_q - 16'd1;
                end

                S_WRESP: begin
                    if (s_bready) st_q <= S_IDLE;
                end

                // ---------------- Read Path ----------------
                S_RD_CMD: begin
                    {sdram_cs_n_o, sdram_ras_n_o, sdram_cas_n_o, sdram_we_n_o} <= CMD_READ;
                    sdram_ba_o   <= cur_bank_w;
                    sdram_addr_o <= fmt_col_addr(cur_col_w);
                    sdram_dqm_o  <= {DQ_BYTES{1'b0}};
                    if ((SUB_BEATS == 2) && !sub_q) begin
                        sub_q <= 1'b1;
                    end else begin
                        sub_q  <= 1'b0;
                        // With SUB_BEATS==2: CMD0 was issued 1 clk earlier -> need CL_CLMP-1 waits after CMD1 for D0
                        // Wait: CMD0 latched at T+1, D0 arrives at T+1+CL_CLMP. CMD1 issued at T+1.
                        // At T+1, S_RD_CAS enters at T+2. S_RD_CAP enters at T+2+wait -> samples at T+3+wait?
                        // Let's align exact cycle below:
                        // If wait_q = CL_CLMP - SUB_BEATS:
                        //   DQ_W=16, CL=2: CMD0 @ T0 (S_RD_CMD,sub=0) -> CMD1 @ T1 (S_RD_CMD,sub=1) ->
                        //     wait=0 -> T2 enters S_RD_CAP(sub=0), samples D0 @ T3 (= T0 + 1 + 2 = T3)!
                        //   DQ_W=16, CL=3: wait=1 -> T2 enters S_RD_CAS(wait=1->0) -> T3 enters S_RD_CAP(sub=0), samples D0 @ T4 (= T0 + 1 + 3)!
                        //   DQ_W=32, CL=2: CMD0 @ T0 (S_RD_CMD,sub=0) -> wait=1 -> T1 enters S_RD_CAS -> T2 enters S_RD_CAP, samples D0 @ T3 (= T0 + 1 + 2)!
                        //   DQ_W=32, CL=3: wait=2 -> T1..T2 S_RD_CAS -> T3 enters S_RD_CAP, samples D0 @ T4 (= T0 + 1 + 3)!
                        if (W_CAS == 16'd0) begin
                            st_q <= S_RD_CAP;
                        end else begin
                            wait_q <= W_CAS;
                            st_q   <= S_RD_CAS;
                        end
                    end
                end

                S_RD_CAS: begin
                    if (wait_q <= 16'd1) st_q <= S_RD_CAP;
                    else                 wait_q <= wait_q - 16'd1;
                end

                S_RD_CAP: begin
                    if ((SUB_BEATS == 2) && !sub_q) begin
                        sub_q <= 1'b1;
                    end else begin
                        sub_q <= 1'b0;
                        st_q  <= S_RRESP;
                    end
                end

                S_RRESP: begin
                    if (s_rready) begin
                        if (cnt_q == 8'd0) begin
                            rd_more_q <= 1'b0;
                            st_q      <= row_open_q ? S_PRE : S_IDLE;
                        end else begin
                            if (rerr_q || nxt_oob_w) begin
                                rerr_q    <= 1'b1;
                                rd_more_q <= 1'b1;
                                st_q      <= row_open_q ? S_PRE : S_RRESP;
                            end else if (row_open_q && same_row_nxt_w) begin
                                st_q <= S_RD_CMD;
                            end else begin
                                rd_more_q <= 1'b1;
                                st_q      <= row_open_q ? S_PRE : S_ACT;
                            end
                        end
                    end
                end

                // ---------------- Precharge (close open bank/row) ----------------
                S_PRE: begin
                    {sdram_cs_n_o, sdram_ras_n_o, sdram_cas_n_o, sdram_we_n_o} <= CMD_PRE;
                    sdram_addr_o <= PRE_ALL_ADDR; // A10=1 closes open bank cleanly without storing bank
                    row_open_q   <= 1'b0;
                    wait_q       <= W_RP;
                    if (is_wr_q) begin
                        if (wlast_q) begin
                            next_after_wait_q <= S_WRESP;
                            st_q <= (W_RP == 16'd0) ? S_WRESP : S_WAIT;
                        end else if (cur_oob_w) begin
                            next_after_wait_q <= S_WR_CAP;
                            st_q <= (W_RP == 16'd0) ? S_WR_CAP : S_WAIT;
                        end else begin
                            next_after_wait_q <= S_ACT;
                            st_q <= (W_RP == 16'd0) ? S_ACT : S_WAIT;
                        end
                    end else begin
                        if (!rd_more_q) begin
                            next_after_wait_q <= S_IDLE;
                            st_q <= (W_RP == 16'd0) ? S_IDLE : S_WAIT;
                        end else if (rerr_q) begin
                            next_after_wait_q <= S_RRESP;
                            st_q <= (W_RP == 16'd0) ? S_RRESP : S_WAIT;
                        end else begin
                            next_after_wait_q <= S_ACT;
                            st_q <= (W_RP == 16'd0) ? S_ACT : S_WAIT;
                        end
                        rd_more_q <= 1'b0;
                    end
                end

                default: st_q <= S_IDLE;
            endcase
        end
    end

    //==========================================================================
    // Non-reset datapath registers (reduces async-reset tree fanout)
    //==========================================================================
    generate
        if (SUB_BEATS == 2) begin : g_rdata16
            always @(posedge clk) begin
                if ((st_q == S_WR_CAP) && s_wvalid) begin
                    data_q <= s_wdata;
                    strb_q <= s_wstrb;
                end else if (st_q == S_RD_CAP) begin
                    if (!sub_q) data_q[0 +: DQ_W]    <= sdram_dq_i;
                    else        data_q[DQ_W +: DQ_W] <= sdram_dq_i;
                end
            end
        end else begin : g_rdata32
            always @(posedge clk) begin
                if ((st_q == S_WR_CAP) && s_wvalid) begin
                    data_q <= s_wdata;
                    strb_q <= s_wstrb;
                end else if (st_q == S_RD_CAP) begin
                    data_q[0 +: DQ_W] <= sdram_dq_i;
                end
            end
        end
    endgenerate

    always @(posedge clk) begin
        if (st_q == S_IDLE) begin
            if (!ref_pend_q && s_awvalid && pick_wr) begin
                addr_q <= s_awaddr;
                id_q   <= s_awid;
                cnt_q  <= s_awlen;
                size_q <= s_awsize;
            end else if (!ref_pend_q && s_arvalid && pick_rd) begin
                addr_q <= s_araddr;
                id_q   <= s_arid;
                cnt_q  <= s_arlen;
                size_q <= s_arsize;
            end
        end else if ((st_q == S_WR_DRV) && ((SUB_BEATS == 1) || sub_q) && !wlast_q) begin
            addr_q <= next_addr_w;
        end else if ((st_q == S_WR_CAP) && s_wvalid && cur_oob_w && !s_wlast) begin
            addr_q <= next_addr_w;
        end else if ((st_q == S_RRESP) && s_rready && (cnt_q != 8'd0)) begin
            addr_q <= next_addr_w;
            cnt_q  <= cnt_q - 8'd1;
        end

        if (st_q == S_WR_DRV)
            sdram_dq_o <= cur_wdata_w;
    end

endmodule
