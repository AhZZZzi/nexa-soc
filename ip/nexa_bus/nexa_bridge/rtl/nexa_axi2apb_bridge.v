//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_axi2apb_bridge.v
//  Module      : nexa_axi2apb_bridge
//  Description : AXI4 (single-beat) to APB4 bridge with 32 x 4 KB slots,
//                registered PSEL / PADDR / PWDATA. The APB response mux is
//                external (nexa_apb_mux).
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.1
//  Notes       : - Single beat only (AxLEN must be 0, guaranteed by CONN).
//                - Slot = PADDR[16:12]. Slot not in SLOT_EN -> SLVERR, no
//                  APB access is started.
//                - FSM: IDLE -> SETUP -> ACCESS -> RESP (one txn at a time).
//------------------------------------------------------------------------------
`timescale 1ns/1ps
`include "nexa_addr_map.vh"

module nexa_axi2apb_bridge #(
    parameter ADDR_W    = 32,
    parameter DATA_W    = 32,
    parameter ID_W      = 4,
    parameter NUM_SLOTS = 32,
    parameter SLOT_W    = 12,                      // 4 KB per slot
    parameter [NUM_SLOTS-1:0] SLOT_EN = `NEXA_APB_SLOT_EN
) (
    input  wire                       clk,
    input  wire                       rst_n,

    // AXI4 slave (single beat)
    input  wire [ID_W-1:0]            s_awid,
    input  wire [ADDR_W-1:0]          s_awaddr,
    input  wire                       s_awvalid,
    output wire                       s_awready,
    input  wire [DATA_W-1:0]          s_wdata,
    input  wire [DATA_W/8-1:0]        s_wstrb,
    input  wire                       s_wvalid,
    output wire                       s_wready,
    output wire [ID_W-1:0]            s_bid,
    output wire [1:0]                 s_bresp,
    output wire                       s_bvalid,
    input  wire                       s_bready,
    input  wire [ID_W-1:0]            s_arid,
    input  wire [ADDR_W-1:0]          s_araddr,
    input  wire                       s_arvalid,
    output wire                       s_arready,
    output wire [ID_W-1:0]            s_rid,
    output wire [DATA_W-1:0]          s_rdata,
    output wire [1:0]                 s_rresp,
    output wire                       s_rlast,
    output wire                       s_rvalid,
    input  wire                       s_rready,

    // APB4 master
    output wire [ADDR_W-1:0]          paddr,
    output wire [NUM_SLOTS-1:0]       psel,
    output wire                       penable,
    output wire                       pwrite,
    output wire [DATA_W-1:0]          pwdata,
    output wire [DATA_W/8-1:0]        pstrb,
    input  wire                       pready,
    input  wire                       pslverr,
    input  wire [DATA_W-1:0]          prdata
);

    localparam SW = DATA_W / 8;
    localparam [1:0] ST_IDLE = 2'd0, ST_SETUP = 2'd1,
                     ST_ACCESS = 2'd2, ST_RESP = 2'd3;

    wire [NUM_SLOTS-1:0] slot_en = SLOT_EN;

    reg [1:0]          state_q;

    reg                aw_pend_q, w_pend_q, ar_pend_q;
    reg [ADDR_W-1:0]   awaddr_q, araddr_q;
    reg [ID_W-1:0]     awid_q, arid_q;
    reg [DATA_W-1:0]   wdata_q;
    reg [SW-1:0]       wstrb_q;

    reg                is_wr_q;
    reg [ID_W-1:0]     id_q;
    reg [ADDR_W-1:0]   paddr_q;
    reg [NUM_SLOTS-1:0] psel_q;
    reg                penable_q, pwrite_q;
    reg [DATA_W-1:0]   pwdata_q;
    reg [SW-1:0]       pstrb_q;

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

    wire [ADDR_W-1:0] go_addr = wr_go ? awaddr_q : araddr_q;
    wire [4:0]        go_slot = go_addr[SLOT_W +: 5];
    wire              slot_ok = slot_en[go_slot];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_q   <= ST_IDLE;
            aw_pend_q <= 1'b0;
            w_pend_q  <= 1'b0;
            ar_pend_q <= 1'b0;
            awaddr_q  <= {ADDR_W{1'b0}};
            araddr_q  <= {ADDR_W{1'b0}};
            awid_q    <= {ID_W{1'b0}};
            arid_q    <= {ID_W{1'b0}};
            wdata_q   <= {DATA_W{1'b0}};
            wstrb_q   <= {SW{1'b0}};
            is_wr_q   <= 1'b0;
            id_q      <= {ID_W{1'b0}};
            paddr_q   <= {ADDR_W{1'b0}};
            psel_q    <= {NUM_SLOTS{1'b0}};
            penable_q <= 1'b0;
            pwrite_q  <= 1'b0;
            pwdata_q  <= {DATA_W{1'b0}};
            pstrb_q   <= {SW{1'b0}};
            bvalid_q  <= 1'b0;
            rvalid_q  <= 1'b0;
            resp_q    <= 2'b00;
            rdata_q   <= {DATA_W{1'b0}};
        end else begin
            // capture incoming requests
            if (aw_hs) begin aw_pend_q <= 1'b1; awaddr_q <= s_awaddr; awid_q <= s_awid; end
            if (w_hs)  begin w_pend_q  <= 1'b1; wdata_q  <= s_wdata;  wstrb_q <= s_wstrb; end
            if (ar_hs) begin ar_pend_q <= 1'b1; araddr_q <= s_araddr; arid_q <= s_arid; end

            case (state_q)
                ST_IDLE: begin
                    if (wr_go | rd_go) begin
                        is_wr_q  <= wr_go;
                        id_q     <= wr_go ? awid_q : arid_q;
                        paddr_q  <= go_addr;
                        pwrite_q <= wr_go;
                        pwdata_q <= wr_go ? wdata_q : {DATA_W{1'b0}};
                        pstrb_q  <= wr_go ? wstrb_q : {SW{1'b0}};
                        if (wr_go) begin aw_pend_q <= 1'b0; w_pend_q <= 1'b0; end
                        else       begin ar_pend_q <= 1'b0; end

                        if (slot_ok) begin
                            psel_q  <= ({{(NUM_SLOTS-1){1'b0}}, 1'b1} << go_slot);
                            state_q <= ST_SETUP;
                        end else begin
                            // unmapped slot: answer SLVERR without APB access
                            resp_q  <= 2'b10;
                            rdata_q <= {DATA_W{1'b0}};
                            if (wr_go) bvalid_q <= 1'b1;
                            else       rvalid_q <= 1'b1;
                            state_q <= ST_RESP;
                        end
                    end
                end

                ST_SETUP: begin
                    penable_q <= 1'b1;
                    state_q   <= ST_ACCESS;
                end

                ST_ACCESS: begin
                    if (pready) begin
                        penable_q <= 1'b0;
                        psel_q    <= {NUM_SLOTS{1'b0}};
                        resp_q    <= pslverr ? 2'b10 : 2'b00;
                        rdata_q   <= prdata;
                        if (is_wr_q) bvalid_q <= 1'b1;
                        else         rvalid_q <= 1'b1;
                        state_q   <= ST_RESP;
                    end
                end

                ST_RESP: begin
                    if (bvalid_q & s_bready) begin
                        bvalid_q <= 1'b0;
                        state_q  <= ST_IDLE;
                    end else if (rvalid_q & s_rready) begin
                        rvalid_q <= 1'b0;
                        state_q  <= ST_IDLE;
                    end
                end

                default: state_q <= ST_IDLE;
            endcase
        end
    end

    assign paddr    = paddr_q;
    assign psel     = psel_q;
    assign penable  = penable_q;
    assign pwrite   = pwrite_q;
    assign pwdata   = pwdata_q;
    assign pstrb    = pstrb_q;

    assign s_bvalid = bvalid_q;
    assign s_bid    = id_q;
    assign s_bresp  = resp_q;
    assign s_rvalid = rvalid_q;
    assign s_rid    = id_q;
    assign s_rdata  = rdata_q;
    assign s_rresp  = resp_q;
    assign s_rlast  = 1'b1;

endmodule
