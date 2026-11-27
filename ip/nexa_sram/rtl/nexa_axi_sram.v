//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_axi_sram.v
//  Module      : nexa_axi_sram
//  Description : AXI4 slave memory (SRAM or Boot ROM) with INCR bursts.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.2
//  Notes       : - INCR bursts only (AxBURST ignored).
//                - CHECK_RANGE=0: addresses beyond the physical depth alias
//                  (wrap) inside the window (old behaviour, default).
//                  CHECK_RANGE=1: a beat whose address lies in the window but
//                  beyond the physical memory is answered SLVERR (reads return
//                  0, writes are dropped), beat by beat, so a burst that runs
//                  past the end fails from the first bad beat on.
//                  WINDOW_BITS = log2(size of the decoded window in bytes),
//                  e.g. 16 for the 64 KB Boot ROM window, 19 for 512 KB SRAM.
//                - One transaction at a time; read/write alternate when both
//                  are pending. 1 beat/clock inside a burst.
//                - READ_ONLY=1 (Boot ROM): writes are consumed and answered
//                  with SLVERR, the array is never written.
//                - Depth = 2**ADDR_BITS words (15 -> 128 KB at 32-bit).
//------------------------------------------------------------------------------
`timescale 1ns/1ps
module nexa_axi_sram #(
    parameter ADDR_W    = 32,
    parameter DATA_W    = 32,
    parameter ID_W      = 4,
    parameter ADDR_BITS = 15,
    parameter READ_ONLY = 0,
    parameter INIT_FILE = "",
    parameter CHECK_RANGE = 0,
    parameter WINDOW_BITS = 20
) (
    input  wire                  clk,
    input  wire                  rst_n,

    input  wire [ID_W-1:0]       s_awid,
    input  wire [ADDR_W-1:0]     s_awaddr,
    input  wire [7:0]            s_awlen,
    input  wire [2:0]            s_awsize,
    input  wire                  s_awvalid,
    output wire                  s_awready,

    input  wire [DATA_W-1:0]     s_wdata,
    input  wire [DATA_W/8-1:0]   s_wstrb,
    input  wire                  s_wlast,
    input  wire                  s_wvalid,
    output wire                  s_wready,

    output wire [ID_W-1:0]       s_bid,
    output wire [1:0]            s_bresp,
    output wire                  s_bvalid,
    input  wire                  s_bready,

    input  wire [ID_W-1:0]       s_arid,
    input  wire [ADDR_W-1:0]     s_araddr,
    input  wire [7:0]            s_arlen,
    input  wire [2:0]            s_arsize,
    input  wire                  s_arvalid,
    output wire                  s_arready,

    output wire [ID_W-1:0]       s_rid,
    output wire [DATA_W-1:0]     s_rdata,
    output wire [1:0]            s_rresp,
    output wire                  s_rlast,
    output wire                  s_rvalid,
    input  wire                  s_rready
);

    localparam BYTE_SH = (DATA_W == 128) ? 4 :
                         (DATA_W == 64)  ? 3 :
                         (DATA_W == 32)  ? 2 :
                         (DATA_W == 16)  ? 1 : 0;

    // physical size in bytes = 2**PHYS_BITS; bits [WINDOW_BITS-1:PHYS_BITS] of
    // the address must be 0 for the beat to hit real memory
    localparam                PHYS_BITS = ADDR_BITS + BYTE_SH;
    localparam [ADDR_W-1:0]   ONE       = {{(ADDR_W-1){1'b0}}, 1'b1};
    localparam [ADDR_W-1:0]   WIN_MASK  = (ONE << WINDOW_BITS) - ONE;
    localparam [ADDR_W-1:0]   PHY_MASK  = (ONE << PHYS_BITS)   - ONE;
    localparam [ADDR_W-1:0]   OOB_MASK  = WIN_MASK & ~PHY_MASK;

    localparam [2:0] S_IDLE    = 3'd0,
                     S_WR      = 3'd1,
                     S_WRESP   = 3'd2,
                     S_RD_REQ  = 3'd3,
                     S_RD_DATA = 3'd4;

    reg [2:0]          state_q;
    reg                last_wr_q;
    reg [ID_W-1:0]     id_q;
    reg [ADDR_W-1:0]   addr_q;
    reg [7:0]          cnt_q;
    reg [2:0]          size_q;
    reg                werr_q;        // some beat of the write burst was out of range

    // current beat (addr_q) outside the physical memory?
    wire oob = (CHECK_RANGE != 0) && ((addr_q & OOB_MASK) != {ADDR_W{1'b0}});

    wire pick_wr = s_awvalid & (~s_arvalid | ~last_wr_q);
    wire pick_rd = s_arvalid & ~pick_wr;

    assign s_awready = (state_q == S_IDLE) & pick_wr;
    assign s_arready = (state_q == S_IDLE) & pick_rd;

    wire [ADDR_W-1:0] incr      = {{(ADDR_W-1){1'b0}}, 1'b1} << size_q;
    wire [ADDR_W-1:0] next_addr = (addr_q & ~(incr - 1'b1)) + incr;

    reg                    mem_en;
    reg  [DATA_W/8-1:0]    mem_we;
    reg  [ADDR_BITS-1:0]   mem_addr;
    wire [DATA_W-1:0]      mem_rdata;

    always @* begin
        mem_en   = 1'b0;
        mem_we   = {(DATA_W/8){1'b0}};
        mem_addr = addr_q[BYTE_SH +: ADDR_BITS];
        case (state_q)
            S_WR: begin
                if (s_wvalid && (READ_ONLY == 0) && !oob) begin
                    mem_en = 1'b1;
                    mem_we = s_wstrb;
                end
            end
            S_RD_REQ: begin
                mem_en = 1'b1;
            end
            S_RD_DATA: begin
                if (s_rready && (cnt_q != 8'd0)) begin
                    mem_en   = 1'b1;
                    mem_addr = next_addr[BYTE_SH +: ADDR_BITS];
                end
            end
            default: ;
        endcase
    end

    nexa_mem_1rw #(
        .DATA_W   (DATA_W),
        .ADDR_BITS(ADDR_BITS),
        .INIT_FILE(INIT_FILE),
        .READ_ONLY(READ_ONLY)
    ) u_mem (
        .clk  (clk),
        .en   (mem_en),
        .we   (mem_we),
        .addr (mem_addr),
        .wdata(s_wdata),
        .rdata(mem_rdata)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_q   <= S_IDLE;
            last_wr_q <= 1'b0;
            id_q      <= {ID_W{1'b0}};
            addr_q    <= {ADDR_W{1'b0}};
            cnt_q     <= 8'd0;
            size_q    <= 3'd0;
            werr_q    <= 1'b0;
        end else begin
            case (state_q)
                S_IDLE: begin
                    if (s_awvalid & s_awready) begin
                        id_q      <= s_awid;
                        addr_q    <= s_awaddr;
                        cnt_q     <= s_awlen;
                        size_q    <= s_awsize;
                        last_wr_q <= 1'b1;
                        werr_q    <= 1'b0;
                        state_q   <= S_WR;
                    end else if (s_arvalid & s_arready) begin
                        id_q      <= s_arid;
                        addr_q    <= s_araddr;
                        cnt_q     <= s_arlen;
                        size_q    <= s_arsize;
                        last_wr_q <= 1'b0;
                        state_q   <= S_RD_REQ;
                    end
                end

                S_WR: begin
                    if (s_wvalid) begin
                        if (oob) werr_q <= 1'b1;
                        addr_q <= next_addr;
                        if (s_wlast) state_q <= S_WRESP;
                    end
                end

                S_WRESP: begin
                    if (s_bready) state_q <= S_IDLE;
                end

                S_RD_REQ: begin
                    state_q <= S_RD_DATA;
                end

                S_RD_DATA: begin
                    if (s_rready) begin
                        if (cnt_q == 8'd0) begin
                            state_q <= S_IDLE;
                        end else begin
                            cnt_q  <= cnt_q - 8'd1;
                            addr_q <= next_addr;
                        end
                    end
                end

                default: state_q <= S_IDLE;
            endcase
        end
    end

    assign s_wready = (state_q == S_WR);
    assign s_bvalid = (state_q == S_WRESP);
    assign s_bid    = id_q;
    assign s_bresp  = ((READ_ONLY != 0) || werr_q) ? 2'b10 : 2'b00;   // SLVERR: ROM write / out of range

    assign s_rvalid = (state_q == S_RD_DATA);
    assign s_rid    = id_q;
    assign s_rdata  = oob ? {DATA_W{1'b0}} : mem_rdata;
    assign s_rresp  = oob ? 2'b10 : 2'b00;
    assign s_rlast  = (cnt_q == 8'd0);

endmodule
