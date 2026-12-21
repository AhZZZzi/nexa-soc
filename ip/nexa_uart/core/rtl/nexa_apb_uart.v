//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_apb_uart.v
//  Module      : nexa_apb_uart
//  Description : APB UART: fractional baud generator, TX / RX FIFOs, parity,
//                1 or 2 stop bits, 5..8 data bits, break, loopback, optional
//                RTS / CTS flow control, level + event interrupts.
//                One instance per port: UART0 (slot 5), UART1 (slot 6) and
//                UART-GPS (slot 7) differ only in parameters.
//                Pad-neutral: separate rxd_i / txd_o, no inout.
//  Clock/Reset : clk / rst_n (async assert, active-low). Single clock domain;
//                rxd_i and cts_n_i are asynchronous and synchronised inside.
//  Version     : 1.1
//  Notes       : Register map (word offsets, 32-bit, byte strobes honoured):
//                0x00 DATA       W  [7:0] push TX FIFO (full: dropped, TX_OVF)
//                                R  [7:0] pop RX FIFO, [8] PE, [9] FE,
//                                   [10] BRK of THAT character; 0 when empty
//                0x04 STATUS     RO [0] TX_FULL  [1] TX_EMPTY (FIFO)
//                                   [2] TX_BUSY (shifter)  [3] RX_EMPTY
//                                   [4] RX_FULL  [5] RX_BUSY  [6] CTS (1 = ok)
//                                   [7] RTS (1 = asserted, we can receive)
//                0x08 CTRL       RW [0] TX_EN  [1] RX_EN  [2] LOOP
//                                   [3] CTS_EN [4] RTS_EN [5] BREAK (hold TX low)
//                0x0C FRAME      RW [1:0] data bits 0=5 1=6 2=7 3=8
//                                   [2] STOP2  [3] PAR_EN  [4] PAR_ODD
//                                   [5] PAR_STICK (parity bit = PAR_ODD)
//                0x10 BAUD       RW [15:0] DIV  [19:16] FRAC
//                                   baud = fclk / (16 * (DIV + FRAC/16))
//                0x14 INT_EN     RW 9 bits, same layout as INT_STAT
//                0x18 INT_STAT   R/W1C [0] RX_THR  level: rx level >= RX_TRIG
//                                   [1] TX_THR  level: tx level <= TX_TRIG
//                                   [2] RX_TMO  sticky: RX data waits, line idle
//                                   [3] RX_OVR  sticky: char lost, RX FIFO full
//                                   [4] FE  [5] PE  [6] BRK  sticky per char
//                                   [7] TX_DONE sticky: last frame sent, empty
//                                   [8] TX_OVF  sticky: write to full TX FIFO
//                                Level bits [1:0] ignore W1C (follow FIFO).
//                0x1C INT_MASKED RO INT_STAT & INT_EN (raw status is INT_STAT)
//                0x20 FIFO_CTRL  RW [7:0] RX_TRIG (reset 1)  [15:8] TX_TRIG (0)
//                0x24 FIFO_LVL   RO [8:0] TX level   [24:16] RX level
//                0x28 CMD        W  [0] flush TX FIFO  [1] flush RX FIFO
//                                (read = 0). Flush drains the FIFO in a few
//                                cycles; writes / pushes are ignored meanwhile.
//                0x2C RX_TMO     RW [15:0] bit times (0 = off). Fires when RX
//                                FIFO is not empty and nothing was received or
//                                read for that long.
//                0x30 CAP        RO [0] flow control  [1] majority sampling
//                                   [15:8] FIFO_ADDR_W  [31:16] 0x5541 ("UA")
//                0x34 VERSION    RO [31:24] major  [23:16] minor  [15:0] 0
//                                (firmware reads it to know which features exist)
//                Write to RO or access to an unmapped offset -> PSLVERR.
//                Reset state is SAFE: TX / RX disabled, pins idle (TXD high,
//                RTS not asserted when RTS_EN is set), no interrupts.
//                A frame in progress is not aborted by clearing TX_EN, it is
//                only not followed by a new one.
//                Baud divisor for a different clock: DIV_RESET / FRAC_RESET.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_apb_uart #(
    parameter FIFO_ADDR_W = 4,           // FIFO depth = 2**FIFO_ADDR_W, 1..8
    parameter DIV_W       = 16,          // width of the integer divisor, 8..16
    parameter SYNC_STAGES = 2,           // >= 2
    parameter RX_MAJORITY = 1,           // 1 = 3-sample majority per bit
    parameter HAS_FLOW    = 1,           // 0 = no RTS / CTS logic (smaller)
    parameter RTS_MARGIN  = 2,           // RTS stops when free space <= margin
    parameter [DIV_W-1:0] DIV_RESET  = 54,   // 100 MHz -> 115200 baud
    parameter [3:0]       FRAC_RESET = 4,
    parameter [5:0]       CTRL_RESET = 6'd0
) (
    input  wire         clk,
    input  wire         rst_n,

    // APB slave
    input  wire         psel,
    input  wire         penable,
    input  wire         pwrite,
    input  wire [11:0]  paddr,
    input  wire [31:0]  pwdata,
    input  wire [3:0]   pstrb,
    output wire [31:0]  prdata,
    output wire         pready,
    output wire         pslverr,

    // UART pads (connect to the pad ring)
    input  wire         rxd_i,
    output wire         txd_o,
    input  wire         cts_n_i,         // active low, ignored if HAS_FLOW = 0
    output wire         rts_n_o,         // active low

    // interrupt -> PLIC
    output wire         irq_o,

    // DMA request hooks (level, registered). Leave open until a DMA uses them.
    output wire         dma_rx_req_o,    // RX level >= RX_TRIG (data to read)
    output wire         dma_tx_req_o     // TX_EN and TX level <= TX_TRIG (room to write)
);

`ifndef SYNTHESIS
    initial begin
        if (FIFO_ADDR_W < 1 || FIFO_ADDR_W > 8) $display("nexa_apb_uart: FIFO_ADDR_W must be 1..8");
        if (DIV_W < 8 || DIV_W > 16)            $display("nexa_apb_uart: DIV_W must be 8..16");
        if (SYNC_STAGES < 2)                    $display("nexa_apb_uart: SYNC_STAGES must be >= 2");
    end
`endif

    localparam DEPTH   = 1 << FIFO_ADDR_W;
    localparam RTS_LIM = (DEPTH > RTS_MARGIN) ? (DEPTH - RTS_MARGIN) : 1;
    localparam RXF_W   = 11;             // {brk, fe, pe, data[7:0]}
    localparam [7:0] CAP_FW = FIFO_ADDR_W;
    localparam [31:0] IP_VERSION = {8'd1, 8'd1, 16'd0};   // major 1, minor 1

    //--------------------------------------------------------------------------
    // APB front-end
    //--------------------------------------------------------------------------
    wire        reg_wr, reg_rd, reg_pwrite;
    wire [11:0] reg_addr;
    wire [31:0] reg_wdata;
    wire [3:0]  reg_wstrb;
    reg  [31:0] reg_rdata;
    reg         reg_err;

    nexa_apb_regif #(.ADDR_W(12), .DATA_W(32)) u_regif (
        .clk(clk), .rst_n(rst_n),
        .psel(psel), .penable(penable), .pwrite(pwrite),
        .paddr(paddr), .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata), .pready(pready), .pslverr(pslverr),
        .reg_wr(reg_wr), .reg_rd(reg_rd), .reg_pwrite(reg_pwrite),
        .reg_addr(reg_addr), .reg_wdata(reg_wdata), .reg_wstrb(reg_wstrb),
        .reg_rdata(reg_rdata), .reg_err(reg_err)
    );

    //--------------------------------------------------------------------------
    // Register offsets (word index = addr[11:2])
    //--------------------------------------------------------------------------
    localparam [9:0] A_DATA       = 10'h000,
                     A_STATUS     = 10'h001,
                     A_CTRL       = 10'h002,
                     A_FRAME      = 10'h003,
                     A_BAUD       = 10'h004,
                     A_INT_EN     = 10'h005,
                     A_INT_STAT   = 10'h006,
                     A_INT_MASKED = 10'h007,
                     A_FIFO_CTRL  = 10'h008,
                     A_FIFO_LVL   = 10'h009,
                     A_CMD        = 10'h00A,
                     A_RX_TMO     = 10'h00B,
                     A_CAP        = 10'h00C,
                     A_VERSION    = 10'h00D;

    // interrupt bit positions
    localparam I_RX_THR = 0, I_TX_THR = 1, I_RX_TMO = 2, I_OVR = 3,
               I_FE     = 4, I_PE     = 5, I_BRK    = 6, I_TX_DONE = 7,
               I_TX_OVF = 8;
    localparam INT_W = 9;

    //--------------------------------------------------------------------------
    // Write helpers
    //--------------------------------------------------------------------------
    wire [31:0] strb_mask = {{8{reg_wstrb[3]}}, {8{reg_wstrb[2]}},
                             {8{reg_wstrb[1]}}, {8{reg_wstrb[0]}}};
    wire [31:0] wd_m      = reg_wdata & strb_mask;

    wire [9:0]  widx = reg_addr[11:2];
    wire        wr_data     = reg_wr && (widx == A_DATA);
    wire        wr_ctrl     = reg_wr && (widx == A_CTRL);
    wire        wr_frame    = reg_wr && (widx == A_FRAME);
    wire        wr_baud     = reg_wr && (widx == A_BAUD);
    wire        wr_int_en   = reg_wr && (widx == A_INT_EN);
    wire        wr_int_stat = reg_wr && (widx == A_INT_STAT);
    wire        wr_fifo_ctl = reg_wr && (widx == A_FIFO_CTRL);
    wire        wr_cmd      = reg_wr && (widx == A_CMD);
    wire        wr_rx_tmo   = reg_wr && (widx == A_RX_TMO);
    wire        rd_data     = reg_rd && (widx == A_DATA);

    //--------------------------------------------------------------------------
    // Configuration registers
    //--------------------------------------------------------------------------
    reg [5:0]        ctrl_q;
    reg [5:0]        frame_q;
    reg [DIV_W-1:0]  div_q;
    reg [3:0]        frac_q;
    reg [INT_W-1:0]  ien_q;
    reg [7:0]        rx_trig_q, tx_trig_q;
    reg [15:0]       tmo_q;

    wire [31:0] ctrl_x  = ctrl_q;
    wire [31:0] frame_x = frame_q;
    wire [31:0] baud_x  = {12'd0, frac_q, {(16-DIV_W){1'b0}}, div_q};
    wire [31:0] ien_x   = ien_q;
    wire [31:0] ftrig_x = {16'd0, tx_trig_q, rx_trig_q};
    wire [31:0] tmo_x   = {16'd0, tmo_q};

    wire [31:0] ctrl_n  = (ctrl_x  & ~strb_mask) | wd_m;
    wire [31:0] frame_n = (frame_x & ~strb_mask) | wd_m;
    wire [31:0] baud_n  = (baud_x  & ~strb_mask) | wd_m;
    wire [31:0] ien_n   = (ien_x   & ~strb_mask) | wd_m;
    wire [31:0] ftrig_n = (ftrig_x & ~strb_mask) | wd_m;
    wire [31:0] tmo_n   = (tmo_x   & ~strb_mask) | wd_m;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ctrl_q    <= CTRL_RESET;
            frame_q   <= 6'd3;                   // 8 data bits, 1 stop, no parity
            div_q     <= DIV_RESET;
            frac_q    <= FRAC_RESET;
            ien_q     <= {INT_W{1'b0}};
            rx_trig_q <= 8'd1;
            tx_trig_q <= 8'd0;
            tmo_q     <= 16'd0;
        end else begin
            if (wr_ctrl)     ctrl_q  <= ctrl_n[5:0];
            if (wr_frame)    frame_q <= frame_n[5:0];
            if (wr_baud) begin
                div_q  <= baud_n[DIV_W-1:0];
                frac_q <= baud_n[19:16];
            end
            if (wr_int_en)   ien_q   <= ien_n[INT_W-1:0];
            if (wr_fifo_ctl) begin
                rx_trig_q <= ftrig_n[7:0];
                tx_trig_q <= ftrig_n[15:8];
            end
            if (wr_rx_tmo)   tmo_q   <= tmo_n[15:0];
        end
    end

    wire tx_en       = ctrl_q[0];
    wire rx_en       = ctrl_q[1];
    wire loop_en     = ctrl_q[2];
    wire cts_en      = ctrl_q[3];
    wire rts_en      = ctrl_q[4];
    wire brk_req     = ctrl_q[5];

    wire [1:0] data_bits = frame_q[1:0];
    wire       stop2     = frame_q[2];
    wire       par_en    = frame_q[3];
    wire       par_odd   = frame_q[4];
    wire       par_stick = frame_q[5];

    //--------------------------------------------------------------------------
    // Baud generator
    //--------------------------------------------------------------------------
    wire tick16, tick_bit;
    wire tx_busy;                        // driven by u_tx below

    // The baud generator also runs while a frame is still being shifted out,
    // so clearing TX_EN never stretches or freezes a frame in progress.
    nexa_uart_baud #(.DIV_W(DIV_W)) u_baud (
        .clk(clk), .rst_n(rst_n),
        .en_i(tx_en | rx_en | tx_busy),
        .div_i(div_q), .frac_i(frac_q),
        .tick16_o(tick16), .tick_bit_o(tick_bit)
    );

    //--------------------------------------------------------------------------
    // CTS input and flow-control decision
    //--------------------------------------------------------------------------
    wire cts_sync;                       // 1 = clear to send; reset value 0
    wire cts_ok;

    generate
        if (HAS_FLOW != 0) begin : g_cts
            nexa_cdc_sync #(.WIDTH(1), .STAGES(SYNC_STAGES)) u_cts (
                .clk(clk), .rst_n(rst_n), .d_i(~cts_n_i), .q_o(cts_sync)
            );
            assign cts_ok = ~cts_en | cts_sync;
        end else begin : g_nocts
            assign cts_sync = 1'b1;
            assign cts_ok   = 1'b1;
        end
    endgenerate

    //--------------------------------------------------------------------------
    // TX path: FIFO + shifter
    //--------------------------------------------------------------------------
    reg         tx_flush_q;
    wire        tx_full, tx_empty;
    wire [FIFO_ADDR_W:0] tx_lvl;
    wire [7:0]  txf_data;
    wire        tx_start_pop;            // shifter takes a byte
    wire        tx_line, tx_done;

    wire        tx_wr_req  = wr_data & reg_wstrb[0];
    wire        tx_push    = tx_wr_req & ~tx_full & ~tx_flush_q;
    wire        txf_pop    = tx_start_pop | tx_flush_q;
    wire        txf_valid;

    assign tx_empty = ~txf_valid;
    assign tx_full  = tx_lvl[FIFO_ADDR_W];     // count never exceeds DEPTH: MSB = full

    nexa_sync_fifo #(.DATA_W(8), .ADDR_W(FIFO_ADDR_W)) u_txf (
        .clk(clk), .rst_n(rst_n),
        .wr_en_i(tx_push), .wr_data_i(wd_m[7:0]),
        .rd_valid_o(txf_valid), .rd_ready_i(txf_pop), .rd_data_o(txf_data),
        .count_o(tx_lvl)
    );

    wire tx_go = tx_en & cts_ok & ~tx_flush_q;

    nexa_uart_tx u_tx (
        .clk(clk), .rst_n(rst_n),
        .tick16_i(tick16),
        .data_bits_i(data_bits), .stop2_i(stop2),
        .par_en_i(par_en), .par_odd_i(par_odd), .par_stick_i(par_stick),
        .go_i(tx_go), .brk_i(brk_req),
        .valid_i(txf_valid & ~tx_flush_q), .data_i(txf_data),
        .ready_o(tx_start_pop),
        .txd_o(tx_line), .busy_o(tx_busy), .done_o(tx_done)
    );

    // pin: idle high while in loopback (the frame stays inside the chip)
    reg txd_pin_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) txd_pin_q <= 1'b1;
        else        txd_pin_q <= loop_en ? 1'b1 : tx_line;
    end
    assign txd_o = txd_pin_q;

    //--------------------------------------------------------------------------
    // RX path: shifter + FIFO
    //--------------------------------------------------------------------------
    reg         rx_flush_q;
    wire        rx_full, rx_empty;
    wire [FIFO_ADDR_W:0] rx_lvl;
    wire [RXF_W-1:0]     rxf_data;
    wire        rxf_valid;

    wire        rx_valid, rx_pe, rx_fe, rx_brk, rx_busy;
    wire [7:0]  rx_data;

    wire        rxd_in = loop_en ? tx_line : rxd_i;

    nexa_uart_rx #(.SYNC_STAGES(SYNC_STAGES), .MAJORITY(RX_MAJORITY)) u_rx (
        .clk(clk), .rst_n(rst_n),
        .tick16_i(tick16), .en_i(rx_en),
        .data_bits_i(data_bits), .par_en_i(par_en),
        .par_odd_i(par_odd), .par_stick_i(par_stick),
        .rxd_i(rxd_in),
        .valid_o(rx_valid), .data_o(rx_data),
        .pe_o(rx_pe), .fe_o(rx_fe), .brk_o(rx_brk),
        .busy_o(rx_busy)
    );

    assign rx_empty = ~rxf_valid;
    assign rx_full  = rx_lvl[FIFO_ADDR_W];     // count never exceeds DEPTH: MSB = full

    wire rx_push = rx_valid & ~rx_full & ~rx_flush_q;
    wire rx_pop  = rd_data & ~rx_empty;
    wire rxf_pop = rx_pop | rx_flush_q;

    nexa_sync_fifo #(.DATA_W(RXF_W), .ADDR_W(FIFO_ADDR_W)) u_rxf (
        .clk(clk), .rst_n(rst_n),
        .wr_en_i(rx_push), .wr_data_i({rx_brk, rx_fe, rx_pe, rx_data}),
        .rd_valid_o(rxf_valid), .rd_ready_i(rxf_pop), .rd_data_o(rxf_data),
        .count_o(rx_lvl)
    );

    //--------------------------------------------------------------------------
    // FIFO flush (drain by popping, so the shared FIFO needs no flush port)
    //--------------------------------------------------------------------------
    wire cmd_tx_flush = wr_cmd & wd_m[0];
    wire cmd_rx_flush = wr_cmd & wd_m[1];
    wire tx_cnt_zero  = tx_empty;
    wire rx_cnt_zero  = rx_empty;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_flush_q <= 1'b0;
            rx_flush_q <= 1'b0;
        end else begin
            if      (cmd_tx_flush) tx_flush_q <= 1'b1;
            else if (tx_cnt_zero)  tx_flush_q <= 1'b0;

            if      (cmd_rx_flush) rx_flush_q <= 1'b1;
            else if (rx_cnt_zero)  rx_flush_q <= 1'b0;
        end
    end

    //--------------------------------------------------------------------------
    // RTS (registered output)
    //--------------------------------------------------------------------------
    reg rts_n_q;
    wire rx_near_full = (rx_lvl >= RTS_LIM);
    wire rts_stop     = rts_en & (~rx_en | rx_near_full);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) rts_n_q <= 1'b1;
        else        rts_n_q <= rts_stop;
    end

    generate
        if (HAS_FLOW != 0) begin : g_rts
            assign rts_n_o = rts_n_q;
        end else begin : g_norts
            assign rts_n_o = 1'b0;
        end
    endgenerate

    //--------------------------------------------------------------------------
    // RX timeout (counts bit times while data waits in the RX FIFO)
    //--------------------------------------------------------------------------
    reg  [15:0] tmo_cnt_q;
    reg         tmo_fired_q;

    wire        tmo_on     = (tmo_q != 16'd0);
    wire        rx_activity = rx_push | rx_pop | rx_flush_q;
    wire        tmo_run    = tick_bit & tmo_on & ~rx_empty & ~tmo_fired_q;
    wire [15:0] tmo_inc    = tmo_cnt_q + 16'd1;
    wire        tmo_ev     = tmo_run & (tmo_inc >= tmo_q);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tmo_cnt_q   <= 16'd0;
            tmo_fired_q <= 1'b0;
        end else if (rx_activity | rx_empty) begin
            tmo_cnt_q   <= 16'd0;
            tmo_fired_q <= 1'b0;
        end else if (tmo_run) begin
            tmo_cnt_q   <= tmo_inc;
            if (tmo_ev) tmo_fired_q <= 1'b1;
        end
    end

    //--------------------------------------------------------------------------
    // Interrupts: level bits [1:0] follow the FIFOs, the rest are sticky
    //--------------------------------------------------------------------------
    // levels widened to 9 bits (max FIFO depth 256) so that the 8-bit trigger
    // is never truncated when FIFO_ADDR_W < 8
    wire [8:0] rx_lvl9   = rx_lvl;
    wire [8:0] tx_lvl9   = tx_lvl;
    wire [8:0] rx_trig_x = {1'b0, rx_trig_q};
    wire [8:0] tx_trig_x = {1'b0, tx_trig_q};

    wire rx_thr_lvl = ~rx_empty & (rx_lvl9 >= rx_trig_x);
    wire tx_thr_lvl = (tx_lvl9 <= tx_trig_x);

    wire ev_ovr     = rx_valid & rx_full & ~rx_flush_q;
    wire ev_fe      = rx_valid & rx_fe;
    wire ev_pe      = rx_valid & rx_pe;
    wire ev_brk     = rx_valid & rx_brk;
    wire ev_tx_done = tx_done & tx_empty;
    wire ev_tx_ovf  = tx_wr_req & tx_full;

    wire [INT_W-1:0] ev_vec = {ev_tx_ovf, ev_tx_done, ev_brk, ev_pe,
                               ev_fe, ev_ovr, tmo_ev, 2'b00};

    reg  [INT_W-1:0] sticky_q;           // bits [1:0] unused (level)
    wire [INT_W-1:0] clr_vec = wr_int_stat ? (wd_m[INT_W-1:0] & {{(INT_W-2){1'b1}}, 2'b00})
                                           : {INT_W{1'b0}};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) sticky_q <= {INT_W{1'b0}};
        else        sticky_q <= (sticky_q & ~clr_vec) | ev_vec;
    end

    wire [INT_W-1:0] int_stat   = {sticky_q[INT_W-1:2], tx_thr_lvl, rx_thr_lvl};
    wire [INT_W-1:0] int_masked = int_stat & ien_q;

    reg irq_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) irq_q <= 1'b0;
        else        irq_q <= (int_masked != {INT_W{1'b0}});
    end
    assign irq_o = irq_q;

    // DMA request hooks: same level conditions as the threshold interrupts,
    // but not masked by INT_EN, and registered (glitch-free).
    reg dma_rx_q, dma_tx_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dma_rx_q <= 1'b0;
            dma_tx_q <= 1'b0;
        end else begin
            dma_rx_q <= rx_thr_lvl;
            dma_tx_q <= tx_thr_lvl & tx_en & ~tx_full;
        end
    end
    assign dma_rx_req_o = dma_rx_q;
    assign dma_tx_req_o = dma_tx_q;

    //--------------------------------------------------------------------------
    // Read mux (combinational in reg_addr / reg_pwrite and live state)
    //--------------------------------------------------------------------------
    wire [31:0] data_rd   = rx_empty ? 32'd0 : {21'd0, rxf_data[10:0]};
    wire [31:0] status_rd = {24'd0, ~rts_n_q & (HAS_FLOW != 0), cts_sync,
                             rx_busy, rx_full, rx_empty, tx_busy,
                             tx_empty, tx_full};
    wire [31:0] lvl_rd    = {7'd0, rx_lvl9, 7'd0, tx_lvl9};
    wire [31:0] cap_rd    = {16'h5541, CAP_FW, 6'd0,
                             (RX_MAJORITY != 0), (HAS_FLOW != 0)};

    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;
        case (reg_addr[11:2])
            A_DATA:       begin reg_rdata = data_rd;                          end
            A_STATUS:     begin reg_rdata = status_rd;  reg_err = reg_pwrite; end
            A_CTRL:       begin reg_rdata = ctrl_x;                           end
            A_FRAME:      begin reg_rdata = frame_x;                          end
            A_BAUD:       begin reg_rdata = baud_x;                           end
            A_INT_EN:     begin reg_rdata = ien_x;                            end
            A_INT_STAT:   begin reg_rdata = {23'd0, int_stat};                end
            A_INT_MASKED: begin reg_rdata = {23'd0, int_masked}; reg_err = reg_pwrite; end
            A_FIFO_CTRL:  begin reg_rdata = ftrig_x;                          end
            A_FIFO_LVL:   begin reg_rdata = lvl_rd;     reg_err = reg_pwrite; end
            A_CMD:        begin reg_rdata = 32'd0;                            end
            A_RX_TMO:     begin reg_rdata = tmo_x;                            end
            A_CAP:        begin reg_rdata = cap_rd;     reg_err = reg_pwrite; end
            A_VERSION:    begin reg_rdata = IP_VERSION; reg_err = reg_pwrite; end
            default:      begin reg_rdata = 32'd0;      reg_err = 1'b1;       end
        endcase
    end

`ifdef FORMAL
    // ------------------------------------------------------------------------
    // Invariants for the formal proof (formal/f_top.v). Not seen by simulation
    // or synthesis.
    // ------------------------------------------------------------------------
    always @* begin
        // FIFO level never exceeds the depth
        assert (!(tx_lvl[FIFO_ADDR_W] && (tx_lvl[FIFO_ADDR_W-1:0] != 0)));
        assert (!(rx_lvl[FIFO_ADDR_W] && (rx_lvl[FIFO_ADDR_W-1:0] != 0)));
        // the cheap "full" flag (MSB of the level) is the same as level == DEPTH
        assert (tx_full == (tx_lvl == DEPTH));
        assert (rx_full == (rx_lvl == DEPTH));
        // never push into a full FIFO
        assert (!(tx_push && tx_full));
        assert (!(rx_push && rx_full));
        // "empty" (valid low) is the same as level == 0 (used by the flush logic)
        assert (tx_empty == (tx_lvl == 0));
        assert (rx_empty == (rx_lvl == 0));
        // APB never inserts wait states
        assert (pready);
    end
`endif

endmodule
