//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_axi_regif.v
//  Module      : nexa_axi_regif
//  Description : Reusable AXI4 slave front-end for register blocks. Turns
//                single-beat AXI transactions into a simple register bus
//                (wr/rd pulse, addr, wdata, wstrb, rdata, err).
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Notes       : - Single beat only (AxLEN ignored): the xbar connectivity
//                  matrix guarantees only the CPU reaches these slaves.
//                - reg_rdata / reg_err must be combinational functions of
//                  reg_addr and reg_pwrite only; reg_addr / reg_wdata come
//                  straight from flops.
//                - reg_wr / reg_rd are 1-cycle pulses.
//                - Write has priority over read; one transaction at a time.
//------------------------------------------------------------------------------
`timescale 1ns/1ps
module nexa_axi_regif #(
    parameter ADDR_W = 32,
    parameter DATA_W = 32,
    parameter ID_W   = 4,
    parameter REG_AW = 16                 // 64 KB register window
) (
    input  wire                  clk,
    input  wire                  rst_n,

    input  wire [ID_W-1:0]       s_awid,
    input  wire [ADDR_W-1:0]     s_awaddr,
    input  wire                  s_awvalid,
    output wire                  s_awready,
    input  wire [DATA_W-1:0]     s_wdata,
    input  wire [DATA_W/8-1:0]   s_wstrb,
    input  wire                  s_wvalid,
    output wire                  s_wready,
    output wire [ID_W-1:0]       s_bid,
    output wire [1:0]            s_bresp,
    output wire                  s_bvalid,
    input  wire                  s_bready,
    input  wire [ID_W-1:0]       s_arid,
    input  wire [ADDR_W-1:0]     s_araddr,
    input  wire                  s_arvalid,
    output wire                  s_arready,
    output wire [ID_W-1:0]       s_rid,
    output wire [DATA_W-1:0]     s_rdata,
    output wire [1:0]            s_rresp,
    output wire                  s_rlast,
    output wire                  s_rvalid,
    input  wire                  s_rready,

    output wire                  reg_wr,
    output wire                  reg_rd,
    output wire                  reg_pwrite,
    output wire [REG_AW-1:0]     reg_addr,
    output wire [DATA_W-1:0]     reg_wdata,
    output wire [DATA_W/8-1:0]   reg_wstrb,
    input  wire [DATA_W-1:0]     reg_rdata,
    input  wire                  reg_err
);

    localparam [2:0] ST_IDLE = 3'd0, ST_WR = 3'd1, ST_WRESP = 3'd2,
                     ST_RD   = 3'd3, ST_RRESP = 3'd4;

    reg [2:0]          state_q;

    // captured requests
    reg                aw_pend_q, w_pend_q, ar_pend_q;
    reg [ADDR_W-1:0]   awaddr_q, araddr_q;
    reg [ID_W-1:0]     awid_q, arid_q;
    reg [DATA_W-1:0]   wdata_q;
    reg [DATA_W/8-1:0] wstrb_q;

    // active transaction
    reg [REG_AW-1:0]   act_addr_q;
    reg [DATA_W-1:0]   act_wdata_q;
    reg [DATA_W/8-1:0] act_wstrb_q;
    reg [ID_W-1:0]     act_id_q;

    // responses
    reg                bvalid_q, rvalid_q;
    reg [1:0]          resp_q;
    reg [DATA_W-1:0]   rdata_q;

    assign s_awready = ~aw_pend_q;
    assign s_wready  = ~w_pend_q;
    assign s_arready = ~ar_pend_q;

    wire aw_hs = s_awvalid & ~aw_pend_q;
    wire w_hs  = s_wvalid  & ~w_pend_q;
    wire ar_hs = s_arvalid & ~ar_pend_q;

    wire wr_go = aw_pend_q & w_pend_q;
    wire rd_go = ar_pend_q & ~wr_go;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_q     <= ST_IDLE;
            aw_pend_q   <= 1'b0;
            w_pend_q    <= 1'b0;
            ar_pend_q   <= 1'b0;
            awaddr_q    <= {ADDR_W{1'b0}};
            araddr_q    <= {ADDR_W{1'b0}};
            awid_q      <= {ID_W{1'b0}};
            arid_q      <= {ID_W{1'b0}};
            wdata_q     <= {DATA_W{1'b0}};
            wstrb_q     <= {(DATA_W/8){1'b0}};
            act_addr_q  <= {REG_AW{1'b0}};
            act_wdata_q <= {DATA_W{1'b0}};
            act_wstrb_q <= {(DATA_W/8){1'b0}};
            act_id_q    <= {ID_W{1'b0}};
            bvalid_q    <= 1'b0;
            rvalid_q    <= 1'b0;
            resp_q      <= 2'b00;
            rdata_q     <= {DATA_W{1'b0}};
        end else begin
            if (aw_hs) begin aw_pend_q <= 1'b1; awaddr_q <= s_awaddr; awid_q <= s_awid; end
            if (w_hs)  begin w_pend_q  <= 1'b1; wdata_q  <= s_wdata;  wstrb_q <= s_wstrb; end
            if (ar_hs) begin ar_pend_q <= 1'b1; araddr_q <= s_araddr; arid_q <= s_arid; end

            case (state_q)
                ST_IDLE: begin
                    if (wr_go) begin
                        act_addr_q  <= awaddr_q[REG_AW-1:0];
                        act_wdata_q <= wdata_q;
                        act_wstrb_q <= wstrb_q;
                        act_id_q    <= awid_q;
                        aw_pend_q   <= 1'b0;
                        w_pend_q    <= 1'b0;
                        state_q     <= ST_WR;
                    end else if (rd_go) begin
                        act_addr_q  <= araddr_q[REG_AW-1:0];
                        act_id_q    <= arid_q;
                        ar_pend_q   <= 1'b0;
                        state_q     <= ST_RD;
                    end
                end

                ST_WR: begin                      // reg_wr pulse is active now
                    resp_q   <= reg_err ? 2'b10 : 2'b00;
                    bvalid_q <= 1'b1;
                    state_q  <= ST_WRESP;
                end

                ST_WRESP: begin
                    if (s_bready) begin
                        bvalid_q <= 1'b0;
                        state_q  <= ST_IDLE;
                    end
                end

                ST_RD: begin                      // reg_rd pulse is active now
                    rdata_q  <= reg_rdata;
                    resp_q   <= reg_err ? 2'b10 : 2'b00;
                    rvalid_q <= 1'b1;
                    state_q  <= ST_RRESP;
                end

                ST_RRESP: begin
                    if (s_rready) begin
                        rvalid_q <= 1'b0;
                        state_q  <= ST_IDLE;
                    end
                end

                default: state_q <= ST_IDLE;
            endcase
        end
    end

    assign reg_wr     = (state_q == ST_WR);
    assign reg_rd     = (state_q == ST_RD);
    assign reg_pwrite = (state_q == ST_WR);
    assign reg_addr   = act_addr_q;
    assign reg_wdata  = act_wdata_q;
    assign reg_wstrb  = act_wstrb_q;

    assign s_bvalid = bvalid_q;
    assign s_bid    = act_id_q;
    assign s_bresp  = resp_q;
    assign s_rvalid = rvalid_q;
    assign s_rid    = act_id_q;
    assign s_rdata  = rdata_q;
    assign s_rresp  = resp_q;
    assign s_rlast  = 1'b1;

endmodule
