//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_axi_err_slave.v
//  Module      : nexa_axi_err_slave
//  Description : AXI4 default slave. Accepts any transaction and answers
//                DECERR (2'b11) so that a bad address never hangs the bus.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Notes       : Write: AW -> all W beats (until WLAST) -> B.
//                Read : AR -> (ARLEN+1) R beats, RDATA = 0.
//------------------------------------------------------------------------------
`timescale 1ns/1ps
module nexa_axi_err_slave #(
    parameter ID_W   = 4,
    parameter DATA_W = 32
) (
    input  wire                clk,
    input  wire                rst_n,

    input  wire [ID_W-1:0]     awid,
    input  wire                awvalid,
    output wire                awready,
    input  wire                wvalid,
    input  wire                wlast,
    output wire                wready,
    output wire [ID_W-1:0]     bid,
    output wire [1:0]          bresp,
    output wire                bvalid,
    input  wire                bready,

    input  wire [ID_W-1:0]     arid,
    input  wire [7:0]          arlen,
    input  wire                arvalid,
    output wire                arready,
    output wire [ID_W-1:0]     rid,
    output wire [DATA_W-1:0]   rdata,
    output wire [1:0]          rresp,
    output wire                rlast,
    output wire                rvalid,
    input  wire                rready
);

    localparam [1:0] W_AW = 2'd0, W_W = 2'd1, W_B = 2'd2;

    reg [1:0]       wst_q;
    reg [ID_W-1:0]  bid_q;

    assign awready = (wst_q == W_AW);
    assign wready  = (wst_q == W_W);
    assign bvalid  = (wst_q == W_B);
    assign bresp   = 2'b11;
    assign bid     = bid_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wst_q <= W_AW;
            bid_q <= {ID_W{1'b0}};
        end else begin
            case (wst_q)
                W_AW: if (awvalid) begin
                          bid_q <= awid;
                          wst_q <= W_W;
                      end
                W_W : if (wvalid && wlast) wst_q <= W_B;
                W_B : if (bready)          wst_q <= W_AW;
                default: wst_q <= W_AW;
            endcase
        end
    end

    reg                rbusy_q;
    reg [7:0]          cnt_q;
    reg [ID_W-1:0]     rid_q;

    assign arready = ~rbusy_q;
    assign rvalid  = rbusy_q;
    assign rlast   = (cnt_q == 8'd0);
    assign rdata   = {DATA_W{1'b0}};
    assign rresp   = 2'b11;
    assign rid     = rid_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rbusy_q <= 1'b0;
            cnt_q   <= 8'd0;
            rid_q   <= {ID_W{1'b0}};
        end else if (!rbusy_q) begin
            if (arvalid) begin
                rbusy_q <= 1'b1;
                rid_q   <= arid;
                cnt_q   <= arlen;
            end
        end else if (rready) begin
            if (cnt_q == 8'd0) rbusy_q <= 1'b0;
            else               cnt_q   <= cnt_q - 8'd1;
        end
    end

endmodule
