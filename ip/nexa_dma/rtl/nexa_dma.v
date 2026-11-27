//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_dma.v
//  Module      : nexa_dma
//  Description : DMA with two sources: memory (AXI4 read) or a 32-bit stream
//                (camera / NPU). AXI4 master (INCR bursts) + AXI4 slave register
//                block. Store-and-forward: collect one burst into an internal
//                buffer, then write it out to memory.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.1
//  Notes       : Registers (offset from the DMA window base):
//                  0x00 CTRL   [0] START (write 1, self-clearing)  [1] IRQ_EN
//                              [2] STREAM (source = stream input, locked while BUSY)
//                  0x04 STATUS [0] BUSY (RO) [1] DONE (W1C) [2] ERR (W1C)
//                  0x08 SRC    source byte address      (word aligned)
//                  0x0C DST    destination byte address (word aligned)
//                  0x10 LEN    length in bytes (multiple of 4, not 0)
//                  0x14 INFO   [15:0] MAX_BEATS (RO)
//                  0x18 XFER   bytes written by the last transfer (RO)
//                SRC / DST / LEN are locked while BUSY.
//                A bad configuration sets DONE + ERR without any transfer.
//                Bursts never cross a 4 KB boundary on source or destination.
//                A non-OKAY BRESP / RRESP stops the transfer after the
//                current burst and sets ERR.
//                irq_o = IRQ_EN & (DONE | ERR).
//                Stream mode (CTRL.STREAM = 1): SRC is ignored, LEN is the
//                maximum number of bytes. The transfer ends when LEN bytes were
//                received or when the stream marks a word with tlast (the
//                words received so far are still written). Read XFER to know
//                how many bytes arrived. Set LEN to the frame size so a frame
//                never spills into the next transfer. Start the DMA before the
//                source starts producing, otherwise its FIFO may overflow.
//                Extension point: add a descriptor fetch in S_IDLE.
//------------------------------------------------------------------------------
`timescale 1ns/1ps
module nexa_dma #(
    parameter ID_W      = 4,
    parameter MAX_BEATS = 16               // 1..256
) (
    input  wire                 clk,
    input  wire                 rst_n,

    // ---------------- AXI4 master (data) ----------------
    output wire [ID_W-1:0]      m_awid,
    output wire [31:0]          m_awaddr,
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
    output wire [31:0]          m_araddr,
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

    // ---------------- AXI4 slave (registers) ----------------
    input  wire [ID_W-1:0]      c_awid,
    input  wire [31:0]          c_awaddr,
    input  wire                 c_awvalid,
    output wire                 c_awready,
    input  wire [31:0]          c_wdata,
    input  wire [3:0]           c_wstrb,
    input  wire                 c_wvalid,
    output wire                 c_wready,
    output wire [ID_W-1:0]      c_bid,
    output wire [1:0]           c_bresp,
    output wire                 c_bvalid,
    input  wire                 c_bready,
    input  wire [ID_W-1:0]      c_arid,
    input  wire [31:0]          c_araddr,
    input  wire                 c_arvalid,
    output wire                 c_arready,
    output wire [ID_W-1:0]      c_rid,
    output wire [31:0]          c_rdata,
    output wire [1:0]           c_rresp,
    output wire                 c_rlast,
    output wire                 c_rvalid,
    input  wire                 c_rready,

    // ---------------- stream input (used when CTRL.STREAM = 1) ----------------
    input  wire [31:0]          str_tdata_i,
    input  wire                 str_tvalid_i,
    output wire                 str_tready_o,
    input  wire                 str_tlast_i,

    output wire                 irq_o
);

    // ------------------------------------------------------------------
    // Register interface
    // ------------------------------------------------------------------
    wire        reg_wr, reg_rd, reg_pwrite;
    wire [15:0] reg_addr;
    wire [31:0] reg_wdata;
    wire [3:0]  reg_wstrb;
    reg  [31:0] reg_rdata;
    reg         reg_err;

    nexa_axi_regif #(.ID_W(ID_W), .REG_AW(16)) u_cfg (
        .clk(clk), .rst_n(rst_n),
        .s_awid(c_awid), .s_awaddr(c_awaddr), .s_awvalid(c_awvalid), .s_awready(c_awready),
        .s_wdata(c_wdata), .s_wstrb(c_wstrb), .s_wvalid(c_wvalid), .s_wready(c_wready),
        .s_bid(c_bid), .s_bresp(c_bresp), .s_bvalid(c_bvalid), .s_bready(c_bready),
        .s_arid(c_arid), .s_araddr(c_araddr), .s_arvalid(c_arvalid), .s_arready(c_arready),
        .s_rid(c_rid), .s_rdata(c_rdata), .s_rresp(c_rresp), .s_rlast(c_rlast),
        .s_rvalid(c_rvalid), .s_rready(c_rready),
        .reg_wr(reg_wr), .reg_rd(reg_rd), .reg_pwrite(reg_pwrite),
        .reg_addr(reg_addr), .reg_wdata(reg_wdata), .reg_wstrb(reg_wstrb),
        .reg_rdata(reg_rdata), .reg_err(reg_err)
    );

    localparam [13:0] A_CTRL = 14'h0, A_STATUS = 14'h1, A_SRC = 14'h2,
                      A_DST  = 14'h3, A_LEN    = 14'h4, A_INFO = 14'h5,
                      A_XFER = 14'h6;

    function [31:0] merge;                 // byte-strobe merge
        input [31:0] old;
        input [31:0] nw;
        input [3:0]  st;
        begin
            merge = { st[3] ? nw[31:24] : old[31:24],
                      st[2] ? nw[23:16] : old[23:16],
                      st[1] ? nw[15:8]  : old[15:8],
                      st[0] ? nw[7:0]   : old[7:0] };
        end
    endfunction

    // ------------------------------------------------------------------
    // State
    // ------------------------------------------------------------------
    localparam [3:0] S_IDLE = 4'd0, S_PLAN = 4'd1, S_AR = 4'd2, S_R = 4'd3,
                     S_AW   = 4'd4, S_W    = 4'd5, S_B  = 4'd6, S_FIN = 4'd7,
                     S_SR   = 4'd8;

    reg [3:0]  state_q;
    reg        irq_en_q;
    reg        stream_q;                   // CTRL.STREAM: source = stream input
    reg        last_q;                     // tlast seen in the current transfer
    reg [31:0] xfer_q;                     // bytes written by the last transfer
    reg [31:0] src_q, dst_q, len_q;        // programmed registers
    reg        busy_q, done_q, err_q;

    reg [31:0] cur_src_q, cur_dst_q;       // working addresses
    reg [29:0] rem_q;                      // words left
    reg [8:0]  beats_q;                    // beats of the current burst (1..256)
    reg [7:0]  blen_q;                     // beats - 1
    reg [8:0]  cnt_q;                      // read beat index
    reg [8:0]  wcnt_q;                     // write beat index
    reg        blk_err_q;                  // a response error was seen

    reg        arvalid_q, awvalid_q, wvalid_q, wlast_q;
    reg [31:0] wdata_q;
    reg [31:0] buf_q [0:MAX_BEATS-1];
    
    localparam BIDX_W = (MAX_BEATS > 1) ? $clog2(MAX_BEATS) : 1;
    localparam [BIDX_W-1:0] IDX_ONE = 1;

    // ---- burst planning (combinational, used only in S_PLAN) ----
    wire [12:0] bytes_s = 13'd4096 - {1'b0, cur_src_q[11:0]};   // 4 .. 4096
    wire [12:0] bytes_d = 13'd4096 - {1'b0, cur_dst_q[11:0]};
    wire [10:0] words_s = bytes_s[12:2];
    wire [10:0] words_d = bytes_d[12:2];
    reg  [29:0] plan_m;
    always @* begin
        plan_m = rem_q;
        if (plan_m > MAX_BEATS) plan_m = MAX_BEATS;
        if (!stream_q && plan_m > {19'd0, words_s}) plan_m = {19'd0, words_s};
        if (plan_m > {19'd0, words_d}) plan_m = {19'd0, words_d};
    end

    wire cfg_bad = (!stream_q && (src_q[1:0] != 2'b00)) | (dst_q[1:0] != 2'b00) |
                   (len_q[1:0] != 2'b00) | (len_q == 32'd0);
    wire start_req = reg_wr && (reg_addr[15:2] == A_CTRL) && reg_wstrb[0] && reg_wdata[0];

    // ------------------------------------------------------------------
    // Sequential logic
    // ------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_q   <= S_IDLE;
            irq_en_q  <= 1'b0;
            stream_q  <= 1'b0;
            last_q    <= 1'b0;
            xfer_q    <= 32'd0;
            src_q     <= 32'd0;
            dst_q     <= 32'd0;
            len_q     <= 32'd0;
            busy_q    <= 1'b0;
            done_q    <= 1'b0;
            err_q     <= 1'b0;
            cur_src_q <= 32'd0;
            cur_dst_q <= 32'd0;
            rem_q     <= 30'd0;
            beats_q   <= 9'd0;
            blen_q    <= 8'd0;
            cnt_q     <= 9'd0;
            wcnt_q    <= 9'd0;
            blk_err_q <= 1'b0;
            arvalid_q <= 1'b0;
            awvalid_q <= 1'b0;
            wvalid_q  <= 1'b0;
            wlast_q   <= 1'b0;
            wdata_q   <= 32'd0;
        end else begin
            // ---- register writes ----
            if (reg_wr) begin
                case (reg_addr[15:2])
                    A_CTRL:   if (reg_wstrb[0]) begin
                                  irq_en_q <= reg_wdata[1];
                                  if (!busy_q) stream_q <= reg_wdata[2];
                              end
                    A_STATUS: begin
                        if (reg_wstrb[0] && reg_wdata[1]) done_q <= 1'b0;   // W1C
                        if (reg_wstrb[0] && reg_wdata[2]) err_q  <= 1'b0;   // W1C
                    end
                    A_SRC:    if (!busy_q) src_q <= merge(src_q, reg_wdata, reg_wstrb);
                    A_DST:    if (!busy_q) dst_q <= merge(dst_q, reg_wdata, reg_wstrb);
                    A_LEN:    if (!busy_q) len_q <= merge(len_q, reg_wdata, reg_wstrb);
                    default: ;
                endcase
            end

            // ---- engine ----
            case (state_q)
                S_IDLE: begin
                    if (start_req && !busy_q) begin
                        if (cfg_bad) begin
                            err_q  <= 1'b1;
                            done_q <= 1'b1;
                        end else begin
                            busy_q    <= 1'b1;
                            cur_src_q <= src_q;
                            cur_dst_q <= dst_q;
                            rem_q     <= len_q[31:2];
                            blk_err_q <= 1'b0;
                            last_q    <= 1'b0;
                            xfer_q    <= 32'd0;
                            state_q   <= S_PLAN;
                        end
                    end
                end

                S_PLAN: begin
                    beats_q   <= plan_m[8:0];
                    blen_q    <= plan_m[7:0] - 8'd1;
                    if (stream_q) begin
                        cnt_q   <= 9'd0;
                        state_q <= S_SR;
                    end else begin
                        arvalid_q <= 1'b1;
                        state_q   <= S_AR;
                    end
                end

                S_AR: begin
                    if (arvalid_q && m_arready) begin
                        arvalid_q <= 1'b0;
                        cnt_q     <= 9'd0;
                        state_q   <= S_R;
                    end
                end

                S_R: begin                          // m_rready = 1 in this state
                    if (m_rvalid) begin
                        buf_q[cnt_q[BIDX_W-1:0]] <= m_rdata;  
                        cnt_q        <= cnt_q + 9'd1;
                        if (m_rresp[1]) blk_err_q <= 1'b1;
                        if (m_rlast) begin
                            awvalid_q <= 1'b1;
                            state_q   <= S_AW;
                        end
                    end
                end

                S_SR: begin                         // str_tready_o = 1 in this state
                    if (str_tvalid_i) begin
                        buf_q[cnt_q[BIDX_W-1:0]] <= str_tdata_i;
                        cnt_q        <= cnt_q + 9'd1;
                        if (str_tlast_i || (cnt_q == beats_q - 9'd1)) begin
                            if (str_tlast_i) begin   // short burst: write what we have
                                last_q  <= 1'b1;
                                beats_q <= cnt_q + 9'd1;
                                blen_q  <= cnt_q[7:0];
                            end
                            awvalid_q <= 1'b1;
                            state_q   <= S_AW;
                        end
                    end
                end

                S_AW: begin
                    if (awvalid_q && m_awready) begin
                        awvalid_q <= 1'b0;
                        wcnt_q    <= 9'd0;
                        wdata_q   <= buf_q[0];
                        wlast_q   <= (beats_q == 9'd1);
                        wvalid_q  <= 1'b1;
                        state_q   <= S_W;
                    end
                end

                S_W: begin
                    if (wvalid_q && m_wready) begin
                        if (wlast_q) begin
                            wvalid_q <= 1'b0;
                            state_q  <= S_B;
                        end else begin
                            wcnt_q  <= wcnt_q + 9'd1;
                            wdata_q <= buf_q[wcnt_q[BIDX_W-1:0] + IDX_ONE]; 
                            wlast_q <= ((wcnt_q + 9'd1) == (beats_q - 9'd1));
                        end
                    end
                end

                S_B: begin                          // m_bready = 1 in this state
                    if (m_bvalid) begin
                        if (m_bresp[1]) blk_err_q <= 1'b1;
                        cur_src_q <= cur_src_q + {21'd0, beats_q, 2'b00};
                        cur_dst_q <= cur_dst_q + {21'd0, beats_q, 2'b00};
                        rem_q     <= rem_q - {21'd0, beats_q};
                        xfer_q    <= xfer_q + {21'd0, beats_q, 2'b00};
                        if (blk_err_q || m_bresp[1] || last_q || (rem_q == {21'd0, beats_q}))
                            state_q <= S_FIN;
                        else
                            state_q <= S_PLAN;
                    end
                end

                S_FIN: begin
                    busy_q  <= 1'b0;
                    done_q  <= 1'b1;
                    if (blk_err_q) err_q <= 1'b1;
                    state_q <= S_IDLE;
                end

                default: state_q <= S_IDLE;
            endcase
        end
    end

    // ------------------------------------------------------------------
    // Register read / error decode
    // ------------------------------------------------------------------
    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;
        case (reg_addr[15:2])
            A_CTRL:   reg_rdata = {29'd0, stream_q, irq_en_q, 1'b0};
            A_STATUS: reg_rdata = {29'd0, err_q, done_q, busy_q};
            A_SRC:    reg_rdata = src_q;
            A_DST:    reg_rdata = dst_q;
            A_LEN:    reg_rdata = len_q;
            A_INFO:   begin reg_rdata = MAX_BEATS; reg_err = reg_pwrite; end
            A_XFER:   begin reg_rdata = xfer_q;    reg_err = reg_pwrite; end
            default:  reg_err = 1'b1;
        endcase
    end

    assign irq_o = irq_en_q & (done_q | err_q);

    // ------------------------------------------------------------------
    // AXI master outputs (all state-register driven)
    // ------------------------------------------------------------------
    assign m_awid    = {ID_W{1'b0}};
    assign m_awaddr  = cur_dst_q;
    assign m_awlen   = blen_q;
    assign m_awsize  = 3'b010;
    assign m_awburst = 2'b01;
    assign m_awvalid = awvalid_q;
    assign m_wdata   = wdata_q;
    assign m_wstrb   = 4'hF;
    assign m_wlast   = wlast_q;
    assign m_wvalid  = wvalid_q;
    assign m_bready  = (state_q == S_B);
    assign m_arid    = {ID_W{1'b0}};
    assign m_araddr  = cur_src_q;
    assign m_arlen   = blen_q;
    assign m_arsize  = 3'b010;
    assign m_arburst = 2'b01;
    assign m_arvalid = arvalid_q;
    assign m_rready  = (state_q == S_R);
    assign str_tready_o = (state_q == S_SR);

endmodule
