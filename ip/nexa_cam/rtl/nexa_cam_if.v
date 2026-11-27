//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_cam_if.v
//  Module      : nexa_cam_if
//  Description : Camera interface. DVP receiver (pclk domain) -> asynchronous
//                FIFO -> two read paths in the system clock domain:
//                  SRC = 0 : CPU pops words through the DATA register
//                  SRC = 1 : AXI-Stream-like output (tdata/tvalid/tready/tlast)
//                            for the DMA stream mode
//                An AXI4 single-beat register slave configures the block.
//  Clock/Reset : clk / rst_n (system, async assert, active-low) and
//                cam_pclk_i (camera pixel clock, reset synchronised inside)
//  Version     : 1.0
//  Registers   : base 0x2002_0000 (word offsets, 32-bit)
//                0x00 CTRL      RW  [0] EN   [1] CONT   [2] SRC   [3] IRQ_EN
//                                   EN is cleared by hardware after one frame
//                                   when CONT = 0 (single shot)
//                0x04 STATUS    RW  [0] BUSY (RO)  [1] DONE  [2] OVERFLOW
//                                   [3] SIZE_ERR  (W1C)
//                                   [4] DATA_VALID (RO)  [5] DATA_LAST (RO)
//                0x08 LAST_PIX  RO  pixels counted in the last frame
//                0x0C EXP_PIX   RW  expected pixels per frame (20 bit)
//                0x10 FRAME_CNT RO  completed frames (16 bit, wraps)
//                0x14 DATA      RO  next FIFO word, popped by the read
//                                   (returns 0 when SRC = 1 or FIFO empty)
//                0x18 INFO      RO  [7:0] FIFO_ADDR_W  [15:8] FMT
//  Notes       : - Pixel packing: 4 x 8-bit pixels per word, first pixel in
//                  bits [7:0] (see nexa_dvp_rx).
//                - Camera data cannot be stalled: when the FIFO is full the
//                  words are dropped and OVERFLOW is set.
//                - Status flags DONE / OVERFLOW / SIZE_ERR are sticky and
//                  clear only by writing 1; set wins over clear.
//                - Capture starts at the next frame start after EN is set.
//                - The pclk-domain buses (last_pix) are sampled in the clock
//                  domain only after the synchronised frame-done event.
//                - cam_pclk_i and clk are asynchronous: constrain the paths
//                  between them with set_clock_groups -asynchronous (or
//                  set_max_delay on the Gray-code pointers).
//                - str_tready_i must be 0 (or the stream unused) until the
//                  DMA stream mode exists; keep SRC = 0.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_cam_if #(
    parameter ID_W              = 4,
    parameter FMT               = 0,         // 0 RAW8, 1 Y from YUYV, 2 RAW16
    parameter VSYNC_BLANK_LEVEL = 1,
    parameter HREF_ACTIVE_LEVEL = 1,
    parameter FIFO_ADDR_W       = 6,         // FIFO depth = 2**FIFO_ADDR_W words
    parameter EXP_PIX_DEF       = 76800      // 320 x 240
) (
    input  wire                clk,
    input  wire                rst_n,

    // ---------------- AXI4 register slave (single beat) ----------------
    input  wire [ID_W-1:0]     s_awid,
    input  wire [31:0]         s_awaddr,
    input  wire                s_awvalid,
    output wire                s_awready,
    input  wire [31:0]         s_wdata,
    input  wire [3:0]          s_wstrb,
    input  wire                s_wvalid,
    output wire                s_wready,
    output wire [ID_W-1:0]     s_bid,
    output wire [1:0]          s_bresp,
    output wire                s_bvalid,
    input  wire                s_bready,
    input  wire [ID_W-1:0]     s_arid,
    input  wire [31:0]         s_araddr,
    input  wire                s_arvalid,
    output wire                s_arready,
    output wire [ID_W-1:0]     s_rid,
    output wire [31:0]         s_rdata,
    output wire [1:0]          s_rresp,
    output wire                s_rlast,
    output wire                s_rvalid,
    input  wire                s_rready,

    // ---------------- DVP camera pins ----------------
    input  wire                cam_pclk_i,
    input  wire                cam_vsync_i,
    input  wire                cam_href_i,
    input  wire [7:0]          cam_data_i,

    // ---------------- pixel word stream (to DMA) ----------------
    output wire [31:0]         str_tdata_o,
    output wire                str_tvalid_o,
    input  wire                str_tready_i,
    output wire                str_tlast_o,

    // ---------------- interrupt ----------------
    output reg                 irq_o
);

    localparam [13:0] A_CTRL = 14'd0, A_STATUS = 14'd1, A_LAST_PIX  = 14'd2,
                      A_EXP  = 14'd3, A_FCNT   = 14'd4, A_DATA      = 14'd5,
                      A_INFO = 14'd6;

    localparam [19:0] EXP_DEF  = EXP_PIX_DEF;
    localparam [7:0]  INFO_AW  = FIFO_ADDR_W;
    localparam [7:0]  INFO_FMT = FMT;

    //--------------------------------------------------------------------------
    // Register bus (shared AXI4 front-end)
    //--------------------------------------------------------------------------
    wire        reg_wr, reg_rd, reg_pwrite;
    wire [15:0] reg_addr;
    wire [31:0] reg_wdata;
    wire [3:0]  reg_wstrb;
    reg  [31:0] reg_rdata;
    reg         reg_err;

    nexa_axi_regif #(.ID_W(ID_W), .REG_AW(16)) u_cfg (
        .clk(clk), .rst_n(rst_n),
        .s_awid(s_awid), .s_awaddr(s_awaddr), .s_awvalid(s_awvalid), .s_awready(s_awready),
        .s_wdata(s_wdata), .s_wstrb(s_wstrb), .s_wvalid(s_wvalid), .s_wready(s_wready),
        .s_bid(s_bid), .s_bresp(s_bresp), .s_bvalid(s_bvalid), .s_bready(s_bready),
        .s_arid(s_arid), .s_araddr(s_araddr), .s_arvalid(s_arvalid), .s_arready(s_arready),
        .s_rid(s_rid), .s_rdata(s_rdata), .s_rresp(s_rresp), .s_rlast(s_rlast),
        .s_rvalid(s_rvalid), .s_rready(s_rready),
        .reg_wr(reg_wr), .reg_rd(reg_rd), .reg_pwrite(reg_pwrite),
        .reg_addr(reg_addr), .reg_wdata(reg_wdata), .reg_wstrb(reg_wstrb),
        .reg_rdata(reg_rdata), .reg_err(reg_err)
    );

    wire [13:0] widx = reg_addr[15:2];

    //--------------------------------------------------------------------------
    // pclk reset: async assert, synchronous release
    //--------------------------------------------------------------------------
    reg [1:0] prst_q;
    always @(posedge cam_pclk_i or negedge rst_n) begin
        if (!rst_n) prst_q <= 2'b00;
        else        prst_q <= {prst_q[0], 1'b1};
    end
    wire prst_n = prst_q[1];

    //--------------------------------------------------------------------------
    // Control registers (clk domain)
    //--------------------------------------------------------------------------
    reg         en_q, cont_q, src_q, irq_en_q;
    reg  [19:0] exp_q;

    wire        en_pclk;
    nexa_cdc_sync #(.WIDTH(1), .STAGES(2)) u_sync_en (
        .clk(cam_pclk_i), .rst_n(prst_n), .d_i(en_q), .q_o(en_pclk)
    );

    //--------------------------------------------------------------------------
    // DVP receiver (pclk domain)
    //--------------------------------------------------------------------------
    wire [31:0] rx_data;
    wire        rx_valid, rx_last;
    wire        rx_fd_tgl, rx_busy;
    wire [19:0] rx_last_pix;

    nexa_dvp_rx #(
        .VSYNC_BLANK_LEVEL(VSYNC_BLANK_LEVEL),
        .HREF_ACTIVE_LEVEL(HREF_ACTIVE_LEVEL),
        .FMT(FMT),
        .PIXCNT_W(20)
    ) u_rx (
        .pclk(cam_pclk_i), .rst_n(prst_n), .en_i(en_pclk),
        .vsync_i(cam_vsync_i), .href_i(cam_href_i), .data_i(cam_data_i),
        .wr_data_o(rx_data), .wr_valid_o(rx_valid), .wr_last_o(rx_last),
        .frame_start_tgl_o(),                       // spare: frame-start event
        .frame_done_tgl_o(rx_fd_tgl),
        .busy_o(rx_busy),
        .last_pix_o(rx_last_pix)
    );

    //--------------------------------------------------------------------------
    // Asynchronous FIFO: {last, data[31:0]}
    //--------------------------------------------------------------------------
    wire        fifo_full;                          // not used: drops are flagged
    wire        fifo_drop_tgl;
    wire        fifo_vld;
    wire [32:0] fifo_rdata;
    wire        fifo_rdy;

    nexa_async_fifo #(
        .DATA_W(33), .ADDR_W(FIFO_ADDR_W), .SYNC_STAGES(2), .LEVEL_EN(0)
    ) u_fifo (
        .wclk(cam_pclk_i), .wrst_n(prst_n),
        .wr_en_i(rx_valid), .wr_data_i({rx_last, rx_data}),
        .full_o(fifo_full), .drop_tgl_o(fifo_drop_tgl),

        .rclk(clk), .rrst_n(rst_n),
        .rd_valid_o(fifo_vld), .rd_ready_i(fifo_rdy),
        .rd_data_o(fifo_rdata), .rd_level_o()
    );

    //--------------------------------------------------------------------------
    // Events from the pclk domain: toggles -> pulses
    //--------------------------------------------------------------------------
    wire [1:0] tgl_s;
    reg  [1:0] tgl_q;
    wire       busy_s;

    nexa_cdc_sync #(.WIDTH(2), .STAGES(2)) u_sync_ev (
        .clk(clk), .rst_n(rst_n), .d_i({fifo_drop_tgl, rx_fd_tgl}), .q_o(tgl_s)
    );

    nexa_cdc_sync #(.WIDTH(1), .STAGES(2)) u_sync_busy (
        .clk(clk), .rst_n(rst_n), .d_i(rx_busy), .q_o(busy_s)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) tgl_q <= 2'b00;
        else        tgl_q <= tgl_s;
    end

    wire fd_p   = tgl_s[0] ^ tgl_q[0];              // frame finished (pclk side)
    wire drop_p = tgl_s[1] ^ tgl_q[1];              // a word was dropped

    //--------------------------------------------------------------------------
    // Frame bookkeeping (clk domain). last_pix is read after the toggle was
    // synchronised, so the pclk-side bus is stable. The size compare is
    // pipelined: fd_p -> capture -> compare -> fd_d2 (all flags together).
    //--------------------------------------------------------------------------
    reg  [19:0] last_pix_q;
    reg         fd_d1_q, fd_d2_q, size_ne_q;
    reg  [15:0] fcnt_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            last_pix_q <= 20'd0;
            fd_d1_q    <= 1'b0;
            fd_d2_q    <= 1'b0;
            size_ne_q  <= 1'b0;
        end else begin
            if (fd_p) last_pix_q <= rx_last_pix;
            fd_d1_q   <= fd_p;
            fd_d2_q   <= fd_d1_q;
            size_ne_q <= (last_pix_q != exp_q);
        end
    end

    //--------------------------------------------------------------------------
    // Read path selection
    //--------------------------------------------------------------------------
    wire data_rd = reg_rd & (widx == A_DATA);
    wire pop_p   = data_rd & fifo_vld & ~src_q;

    assign fifo_rdy     = src_q ? str_tready_i : pop_p;
    assign str_tdata_o  = fifo_rdata[31:0];
    assign str_tlast_o  = fifo_rdata[32];
    assign str_tvalid_o = src_q & fifo_vld;

    //--------------------------------------------------------------------------
    // Register file
    //--------------------------------------------------------------------------
    reg done_q, ovf_q, size_err_q;

    wire wr_ctrl   = reg_wr & (widx == A_CTRL)   & reg_wstrb[0];
    wire wr_status = reg_wr & (widx == A_STATUS) & reg_wstrb[0];
    wire wr_exp    = reg_wr & (widx == A_EXP);

    wire ev_done = fd_d2_q;
    wire ev_ovf  = drop_p;
    wire ev_size = fd_d2_q & size_ne_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            en_q       <= 1'b0;
            cont_q     <= 1'b0;
            src_q      <= 1'b0;
            irq_en_q   <= 1'b0;
            exp_q      <= EXP_DEF;
            done_q     <= 1'b0;
            ovf_q      <= 1'b0;
            size_err_q <= 1'b0;
            fcnt_q     <= 16'd0;
            irq_o      <= 1'b0;
        end else begin
            // single shot: EN clears itself when the frame is complete
            if (ev_done && !cont_q) en_q <= 1'b0;
            if (ev_done)            fcnt_q <= fcnt_q + 16'd1;

            if (wr_ctrl) begin
                en_q     <= reg_wdata[0];
                cont_q   <= reg_wdata[1];
                src_q    <= reg_wdata[2];
                irq_en_q <= reg_wdata[3];
            end

            if (wr_exp) begin
                if (reg_wstrb[0]) exp_q[7:0]   <= reg_wdata[7:0];
                if (reg_wstrb[1]) exp_q[15:8]  <= reg_wdata[15:8];
                if (reg_wstrb[2]) exp_q[19:16] <= reg_wdata[19:16];
            end

            // sticky flags: set wins over write-1-to-clear
            done_q     <= (done_q     & ~(wr_status & reg_wdata[1])) | ev_done;
            ovf_q      <= (ovf_q      & ~(wr_status & reg_wdata[2])) | ev_ovf;
            size_err_q <= (size_err_q & ~(wr_status & reg_wdata[3])) | ev_size;

            irq_o <= irq_en_q & (done_q | ovf_q | size_err_q);
        end
    end

    // read data / error: combinational function of the address and state only
    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;
        case (widx)
            A_CTRL:     reg_rdata = {28'd0, irq_en_q, src_q, cont_q, en_q};
            A_STATUS:   reg_rdata = {26'd0, fifo_rdata[32] & fifo_vld, fifo_vld,
                                     size_err_q, ovf_q, done_q, busy_s};
            A_LAST_PIX: begin reg_rdata = {12'd0, last_pix_q}; reg_err = reg_pwrite; end
            A_EXP:      reg_rdata = {12'd0, exp_q};
            A_FCNT:     begin reg_rdata = {16'd0, fcnt_q};     reg_err = reg_pwrite; end
            A_DATA:     begin
                            reg_rdata = (fifo_vld & ~src_q) ? fifo_rdata[31:0] : 32'd0;
                            reg_err   = reg_pwrite;
                        end
            A_INFO:     begin reg_rdata = {16'd0, INFO_FMT, INFO_AW}; reg_err = reg_pwrite; end
            default:    reg_err = 1'b1;
        endcase
    end

endmodule
