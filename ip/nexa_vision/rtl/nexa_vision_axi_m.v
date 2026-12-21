//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_vision_axi_m.v
//  Module      : nexa_vision_axi_m
//  Description : Technology-independent AXI4 read-burst master for Vision Acc.
//                Streams 32-bit words from memory via INCR bursts of up to
//                MAX_BEATS beats while never crossing a 4 KB boundary.
//                Includes a 1-word output holding register with rd_ready_i
//                backpressure and zero combinational I/O feedthrough.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 2.0
//  Notes       : - Pure IEEE 1364-2001 Verilog (ASIC / OpenLane / FPGA portable).
//                - rd_data_o / rd_last_o are non-reset datapath FFs gated by
//                  rd_valid_o to minimise ASIC reset-tree fanout.
//                - err_o is sticky; cleared by clr_err_i, set on non-OKAY RRESP.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_vision_axi_m #(
    parameter ID_W      = 4,
    parameter ADDR_W    = 32,
    parameter MAX_BEATS = 16
) (
    input  wire                 clk,
    input  wire                 rst_n,

    // ---------------- AXI4 master ----------------
    output wire [ID_W-1:0]      m_awid,
    output wire [ADDR_W-1:0]    m_awaddr,
    output wire [7:0]           m_awlen,
    output wire [2:0]           m_awsize,
    output wire [1:0]           m_awburst,
    output wire                 m_awvalid,
    input  wire                 m_awready,
    output wire [31:0]          m_wdata,
    output wire [3:0]           m_wstrb,
    output wire                 m_wlast,
    output wire                 m_wvalid,
    input  wire                 m_wready,
    input  wire [ID_W-1:0]      m_bid,
    input  wire [1:0]           m_bresp,
    input  wire                 m_bvalid,
    output wire                 m_bready,
    output wire [ID_W-1:0]      m_arid,
    output wire [ADDR_W-1:0]    m_araddr,
    output wire [7:0]           m_arlen,
    output wire [2:0]           m_arsize,
    output wire [1:0]           m_arburst,
    output wire                 m_arvalid,
    input  wire                 m_arready,
    input  wire [ID_W-1:0]      m_rid,
    input  wire [31:0]          m_rdata,
    input  wire [1:0]           m_rresp,
    input  wire                 m_rlast,
    input  wire                 m_rvalid,
    output wire                 m_rready,

    // ---------------- read stream interface ----------------
    input  wire                 rd_start_i,
    input  wire [ADDR_W-1:0]    rd_addr_i,
    input  wire [21:0]          rd_words_i,
    output reg                  rd_valid_o,
    output reg  [31:0]          rd_data_o,
    output reg                  rd_last_o,
    input  wire                 rd_ready_i,
    output wire                 rd_busy_o,

    // ---------------- status ----------------
    input  wire                 clr_err_i,
    output reg                  err_o
);

    localparam [1:0] R_IDLE = 2'd0,
                     R_PLAN = 2'd1,
                     R_AR   = 2'd2,
                     R_R    = 2'd3;

    localparam [8:0] BEATS_CAP = (MAX_BEATS < 1)   ? 9'd1 :
                                 (MAX_BEATS > 256) ? 9'd256 : MAX_BEATS[8:0];

    reg [1:0]        rstate_q;
    reg [ADDR_W-1:0] raddr_q;
    reg [21:0]       rrem_q;
    reg [8:0]        rbeats_q;
    reg              arvalid_q;

    // Tie unused write channels cleanly idle
    assign m_awid    = {ID_W{1'b0}};
    assign m_awaddr  = {ADDR_W{1'b0}};
    assign m_awlen   = 8'd0;
    assign m_awsize  = 3'b010;
    assign m_awburst = 2'b01;
    assign m_awvalid = 1'b0;
    assign m_wdata   = 32'd0;
    assign m_wstrb   = 4'b0000;
    assign m_wlast   = 1'b0;
    assign m_wvalid  = 1'b0;
    assign m_bready  = 1'b1;

    // 4 KB boundary calculation (1..1024 words remaining in current 4 KB page)
    wire [12:0] rbytes_4k = 13'd4096 - {1'b0, raddr_q[11:0]};
    wire [10:0] rwords_4k = rbytes_4k[12:2];

    reg [21:0] rplan;
    always @* begin
        rplan = rrem_q;
        if (rplan > {13'd0, BEATS_CAP}) rplan = {13'd0, BEATS_CAP};
        if (rplan > {11'd0, rwords_4k}) rplan = {11'd0, rwords_4k};
    end

    wire r_can_take = !rd_valid_o || rd_ready_i;
    wire r_hs       = (rstate_q == R_R) && m_rvalid && r_can_take;

    wire [8:0] arlen_m1 = rbeats_q - 9'd1;

    wire _unused_ok = &{1'b0, m_awready, m_wready, m_bid, m_bresp, m_bvalid, m_rid, rbytes_4k[1:0], arlen_m1[8]};

    // Control + counters with async reset
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rstate_q   <= R_IDLE;
            raddr_q    <= {ADDR_W{1'b0}};
            rrem_q     <= 22'd0;
            rbeats_q   <= 9'd0;
            arvalid_q  <= 1'b0;
            rd_valid_o <= 1'b0;
            err_o      <= 1'b0;
        end else begin
            if (clr_err_i) err_o <= 1'b0;

            if (rd_valid_o && rd_ready_i && !r_hs) begin
                rd_valid_o <= 1'b0;
            end

            case (rstate_q)
                R_IDLE: begin
                    if (rd_start_i && (rd_words_i != 22'd0) && !rd_valid_o) begin
                        raddr_q  <= rd_addr_i;
                        rrem_q   <= rd_words_i;
                        rstate_q <= R_PLAN;
                    end
                end
                R_PLAN: begin
                    rbeats_q  <= rplan[8:0];
                    arvalid_q <= 1'b1;
                    rstate_q  <= R_AR;
                end
                R_AR: begin
                    if (arvalid_q && m_arready) begin
                        arvalid_q <= 1'b0;
                        rstate_q  <= R_R;
                    end
                end
                R_R: begin
                    if (r_hs) begin
                        rd_valid_o <= 1'b1;
                        if (m_rresp != 2'b00) err_o <= 1'b1;
                        if (m_rlast) begin
                            raddr_q <= raddr_q + {{(ADDR_W-11){1'b0}}, rbeats_q, 2'b00};
                            rrem_q  <= rrem_q - {13'd0, rbeats_q};
                            if (rrem_q == {13'd0, rbeats_q}) begin
                                rstate_q <= R_IDLE;
                            end else begin
                                rstate_q <= R_PLAN;
                            end
                        end
                    end
                end
                default: rstate_q <= R_IDLE;
            endcase
        end
    end

    // Non-reset datapath holding FFs (gated by rd_valid_o / r_hs)
    always @(posedge clk) begin
        if (r_hs) begin
            rd_data_o <= m_rdata;
            rd_last_o <= m_rlast && (rrem_q == {13'd0, rbeats_q});
        end else if (rd_valid_o && rd_ready_i) begin
            rd_last_o <= 1'b0;
        end
    end

    assign m_arid    = {ID_W{1'b0}};
    assign m_araddr  = raddr_q;
    assign m_arlen   = arlen_m1[7:0];
    assign m_arsize  = 3'b010;
    assign m_arburst = 2'b01;
    assign m_arvalid = arvalid_q;
    assign m_rready  = (rstate_q == R_R) && r_can_take;
    assign rd_busy_o = (rstate_q != R_IDLE) || rd_valid_o;

endmodule
