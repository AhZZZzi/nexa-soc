//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_i2c_core.v
//  Module      : nexa_i2c_core
//  Description : Protocol sequencer, TX command FIFO, RX byte FIFO, 9-clock
//                bus recovery, SCL stretch timeout monitor, and optional
//                internal loopback wrapping nexa_i2c_master.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Command fmt : 12-bit TX FIFO entry:
//                  [7:0]  DATA      write byte, or (read bytes - 1) when RD=1
//                                   (0 = 1 byte, N = N+1 bytes up to 256)
//                  [8]    RD        0 = write byte, 1 = read burst
//                  [9]    START     1 = issue START / Repeated-START first
//                  [10]   STOP      1 = issue STOP after byte / burst
//                  [11]   NACK      1 = send NACK on last read (forced if STOP=1)
//  Notes       : - Reuses nexa_i2c_master and nexa_sync_fifo (ip/nexa_common).
//                - Open-drain pin interface (no tri-state inside RTL), portable
//                  across ASIC standard cells and all FPGA families.
//                - Multi-byte reads automatically clock-stretch (pause SCL low)
//                  while RX FIFO is full so RX data is never lost.
//                - Divider is clamped to >= 3 inside the core so the 2-FF pin
//                  synchronisers in nexa_i2c_master always sample reliably.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_i2c_core #(
    parameter FIFO_AW  = 3,
    parameter HAS_TMO  = 1,
    parameter HAS_LOOP = 1
) (
    input  wire                clk,
    input  wire                rst_n,

    // configuration & commands
    input  wire                en_i,
    input  wire                auto_stop_nack_i,
    input  wire                loop_i,
    input  wire                bus_rec_i,
    input  wire                flush_tx_i,
    input  wire                flush_rx_i,
    input  wire [15:0]         div_i,
    input  wire [15:0]         tmo_limit_i,

    // TX command FIFO interface
    input  wire                tx_push_i,
    input  wire [11:0]         tx_cmd_i,
    output wire                tx_full_o,
    output wire                tx_empty_o,
    output wire [FIFO_AW:0]    tx_count_o,
    output wire                tx_ovr_pulse_o,

    // RX data FIFO interface
    input  wire                rx_pop_i,
    output wire [7:0]          rx_rdata_o,
    output wire                rx_full_o,
    output wire                rx_empty_o,
    output wire [FIFO_AW:0]    rx_count_o,
    output reg                 rx_ovr_pulse_o,

    // status & event pulses
    output wire                busy_o,
    output reg                 bus_active_o,
    output wire                scl_line_o,
    output wire                sda_line_o,
    output reg                 done_pulse_o,
    output reg                 nack_pulse_o,
    output reg                 tmo_pulse_o,

    // open-drain I2C pins
    output wire                scl_oe_o,
    output wire                sda_oe_o,
    input  wire                scl_i,
    input  wire                sda_i
);

    localparam [FIFO_AW:0] FIFO_DEPTH = {1'b1, {FIFO_AW{1'b0}}};

    // nexa_i2c_master command codes
    localparam [2:0] MC_START     = 3'd0,
                     MC_WRITE     = 3'd1,
                     MC_READ_ACK  = 3'd2,
                     MC_READ_NACK = 3'd3,
                     MC_STOP      = 3'd4;

    // Sequencer FSM states
    localparam [3:0] S_IDLE       = 4'd0,
                     S_START      = 4'd1,
                     S_START_W    = 4'd2,
                     S_BYTE       = 4'd3,
                     S_BYTE_W     = 4'd4,
                     S_STOP       = 4'd5,
                     S_STOP_W     = 4'd6,
                     S_DRAIN_TX   = 4'd7,
                     S_REC_CLK    = 4'd8,
                     S_REC_CLK_W  = 4'd9,
                     S_REC_STOP   = 4'd10,
                     S_REC_STOP_W = 4'd11;

    //--------------------------------------------------------------------------
    // Synchronised line monitor for STATUS (2-FF per line, reset high = idle)
    //--------------------------------------------------------------------------
    reg [1:0] scl_mon_q, sda_mon_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            scl_mon_q <= 2'b11;
            sda_mon_q <= 2'b11;
        end else begin
            scl_mon_q <= {scl_mon_q[0], scl_i};
            sda_mon_q <= {sda_mon_q[0], sda_i};
        end
    end
    assign scl_line_o = scl_mon_q[1];
    assign sda_line_o = sda_mon_q[1];

    //--------------------------------------------------------------------------
    // TX & RX FIFOs (nexa_sync_fifo)
    //--------------------------------------------------------------------------
    reg              tx_flush_q, rx_flush_q;
    wire             tx_valid, rx_valid;
    wire [11:0]      tx_rdata;
    wire [FIFO_AW:0] tx_count_w, rx_count_w;

    assign tx_empty_o     = ~tx_valid;
    assign tx_full_o      = (tx_count_w == FIFO_DEPTH);
    assign tx_count_o     = tx_count_w;
    assign tx_ovr_pulse_o = tx_push_i & tx_full_o;

    assign rx_empty_o     = ~rx_valid;
    assign rx_full_o      = (rx_count_w == FIFO_DEPTH);
    assign rx_count_o     = rx_count_w;

    reg  [3:0]  st_q;
    reg  [10:0] cur_cmd_q;
    reg  [7:0]  rd_rem_q;
    reg         drain_nack_q;

    wire [7:0]  cur_data = cur_cmd_q[7:0];
    wire        cur_rd   = cur_cmd_q[8];
    wire        cur_stop = cur_cmd_q[9];
    wire        cur_nack = cur_cmd_q[10];

    wire m_ready, m_done, m_ack, m_busy;
    wire [7:0] m_rdata;

    wire can_chain_w = !tx_flush_q && !flush_tx_i && !bus_rec_i && en_i && tx_valid;
    wire tx_pop_idle = (st_q == S_IDLE) && tx_valid && (tx_flush_q || flush_tx_i || (en_i && !bus_rec_i && !m_busy));
    wire tx_pop_load = (st_q == S_IDLE) && can_chain_w && !m_busy;
    wire tx_pop_chain = (st_q == S_BYTE_W) && m_done && can_chain_w &&
                        ((cur_rd && (rd_rem_q == 8'd0) && !cur_stop) ||
                         (!cur_rd && m_ack && !cur_stop));
    wire tx_pop_drain = (st_q == S_DRAIN_TX) && tx_valid;
    wire tx_pop_w     = tx_pop_idle | tx_pop_chain | tx_pop_drain;

    nexa_sync_fifo #(.DATA_W(12), .ADDR_W(FIFO_AW)) u_tx_fifo (
        .clk(clk), .rst_n(rst_n),
        .wr_en_i(tx_push_i & ~tx_full_o),
        .wr_data_i(tx_cmd_i),
        .rd_valid_o(tx_valid),
        .rd_ready_i(tx_pop_w),
        .rd_data_o(tx_rdata),
        .count_o(tx_count_w)
    );

    wire rx_push_w = (st_q == S_BYTE_W) && m_done && cur_rd && !rx_full_o;
    wire rx_pop_w  = (rx_pop_i | rx_flush_q | flush_rx_i) & rx_valid;

    nexa_sync_fifo #(.DATA_W(8), .ADDR_W(FIFO_AW)) u_rx_fifo (
        .clk(clk), .rst_n(rst_n),
        .wr_en_i(rx_push_w),
        .wr_data_i(m_rdata),
        .rd_valid_o(rx_valid),
        .rd_ready_i(rx_pop_w),
        .rd_data_o(rx_rdata_o),
        .count_o(rx_count_w)
    );

    //--------------------------------------------------------------------------
    // Byte-command I2C master
    //--------------------------------------------------------------------------
    wire [15:0] div_eff  = (div_i < 16'd3) ? 16'd3 : div_i;
    wire        loop_eff = (HAS_LOOP != 0) && loop_i;

    wire       m_scl_oe, m_sda_oe;
    wire       m_scl_in = loop_eff ? ~m_scl_oe : scl_i;
    wire       m_sda_in = loop_eff ? ~m_sda_oe : sda_i;

    assign scl_oe_o = loop_eff ? 1'b0 : m_scl_oe;
    assign sda_oe_o = loop_eff ? 1'b0 : m_sda_oe;

    reg        m_valid_r;
    reg  [2:0] m_cmd_r;
    reg  [7:0] m_wdata_r;

    always @* begin
        m_valid_r = 1'b0;
        m_cmd_r   = MC_STOP;
        m_wdata_r = cur_data;
        case (st_q)
            S_START:    begin m_valid_r = 1'b1; m_cmd_r = MC_START; end
            S_BYTE:     begin
                // Pause before issuing the next read byte while RX FIFO is full
                m_valid_r = cur_rd ? ~rx_full_o : 1'b1;
                m_cmd_r   = cur_rd ? ((rd_rem_q != 8'd0) ? MC_READ_ACK
                                     : ((cur_nack || cur_stop) ? MC_READ_NACK : MC_READ_ACK))
                                   : MC_WRITE;
            end
            S_STOP:     begin m_valid_r = 1'b1; m_cmd_r = MC_STOP; end
            S_REC_CLK:  begin m_valid_r = 1'b1; m_cmd_r = MC_READ_NACK; end
            S_REC_STOP: begin m_valid_r = 1'b1; m_cmd_r = MC_STOP; end
            default:    ;
        endcase
    end

    nexa_i2c_master u_master (
        .clk(clk), .rst_n(rst_n),
        .div_i(div_eff),
        .cmd_valid_i(m_valid_r),
        .cmd_i(m_cmd_r),
        .wdata_i(m_wdata_r),
        .cmd_ready_o(m_ready),
        .done_o(m_done),
        .rdata_o(m_rdata),
        .ack_o(m_ack),
        .busy_o(m_busy),
        .scl_oe_o(m_scl_oe),
        .sda_oe_o(m_sda_oe),
        .scl_i(m_scl_in),
        .sda_i(m_sda_in)
    );

    //--------------------------------------------------------------------------
    // Optional SCL stretch / bus timeout monitor (counters non-reset, sync-cleared)
    //--------------------------------------------------------------------------
    generate
        if (HAS_TMO != 0) begin : g_tmo
            reg [7:0]  tmo_sub_q;
            reg [15:0] tmo_cnt_q;
            reg        tmo_fired_q;

            wire tmo_fire_w = m_busy && (tmo_limit_i != 16'd0) &&
                              (tmo_sub_q == 8'hFF) && !tmo_fired_q &&
                              (tmo_cnt_q >= tmo_limit_i);

            always @(posedge clk) begin
                if (!m_busy || (tmo_limit_i == 16'd0)) begin
                    tmo_sub_q   <= 8'd0;
                    tmo_cnt_q   <= 16'd0;
                    tmo_fired_q <= 1'b0;
                end else begin
                    tmo_sub_q <= tmo_sub_q + 8'd1;
                    if ((tmo_sub_q == 8'hFF) && !tmo_fired_q) begin
                        if (tmo_cnt_q >= tmo_limit_i) tmo_fired_q <= 1'b1;
                        else                          tmo_cnt_q   <= tmo_cnt_q + 16'd1;
                    end
                end
            end

            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) tmo_pulse_o <= 1'b0;
                else        tmo_pulse_o <= tmo_fire_w;
            end
        end else begin : g_no_tmo
            /* verilator lint_off UNUSEDSIGNAL */
            wire _unused_tmo = &{1'b0, tmo_limit_i};
            /* verilator lint_on UNUSEDSIGNAL */
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) tmo_pulse_o <= 1'b0;
                else        tmo_pulse_o <= 1'b0;
            end
        end
    endgenerate

    //--------------------------------------------------------------------------
    // Sequencer FSM
    //--------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st_q           <= S_IDLE;
            bus_active_o   <= 1'b0;
            drain_nack_q   <= 1'b0;
            tx_flush_q     <= 1'b0;
            rx_flush_q     <= 1'b0;
            done_pulse_o   <= 1'b0;
            nack_pulse_o   <= 1'b0;
            rx_ovr_pulse_o <= 1'b0;
        end else begin
            done_pulse_o   <= 1'b0;
            nack_pulse_o   <= 1'b0;
            rx_ovr_pulse_o <= 1'b0;

            if (flush_tx_i && tx_valid)         tx_flush_q <= 1'b1;
            else if (!tx_valid)                 tx_flush_q <= 1'b0;

            if (flush_rx_i && rx_valid)         rx_flush_q <= 1'b1;
            else if (!rx_valid)                 rx_flush_q <= 1'b0;

            case (st_q)
                S_IDLE: begin
                    drain_nack_q <= 1'b0;
                    if (bus_rec_i && !m_busy) begin
                        st_q <= S_REC_CLK;
                    end else if (!tx_flush_q && !flush_tx_i && en_i && tx_valid && !m_busy) begin
                        if (tx_rdata[9]) begin
                            bus_active_o <= 1'b1;
                            st_q         <= S_START;
                        end else begin
                            st_q         <= S_BYTE;
                        end
                    end
                end

                S_START: begin
                    if (m_ready) st_q <= S_START_W;
                end

                S_START_W: begin
                    if (m_done) st_q <= S_BYTE;
                end

                S_BYTE: begin
                    if (m_valid_r && m_ready) st_q <= S_BYTE_W;
                end

                S_BYTE_W: begin
                    if (m_done) begin
                        if (cur_rd) begin
                            if (rx_full_o) rx_ovr_pulse_o <= 1'b1;
                            if (rd_rem_q != 8'd0) begin
                                st_q <= S_BYTE;
                            end else if (cur_stop) begin
                                st_q <= S_STOP;
                            end else if (tx_pop_chain) begin
                                if (tx_rdata[9]) begin
                                    bus_active_o <= 1'b1;
                                    st_q         <= S_START;
                                end else begin
                                    st_q         <= S_BYTE;
                                end
                            end else begin
                                st_q <= S_IDLE;
                            end
                        end else if (!m_ack) begin
                            nack_pulse_o <= 1'b1;
                            if (auto_stop_nack_i) begin
                                drain_nack_q <= 1'b1;
                                st_q         <= S_STOP;
                            end else begin
                                st_q         <= cur_stop ? S_STOP : S_IDLE;
                            end
                        end else if (cur_stop) begin
                            st_q <= S_STOP;
                        end else if (tx_pop_chain) begin
                            if (tx_rdata[9]) begin
                                bus_active_o <= 1'b1;
                                st_q         <= S_START;
                            end else begin
                                st_q         <= S_BYTE;
                            end
                        end else begin
                            st_q <= S_IDLE;
                        end
                    end
                end

                S_STOP: begin
                    if (m_ready) st_q <= S_STOP_W;
                end

                S_STOP_W: begin
                    if (m_done) begin
                        bus_active_o <= 1'b0;
                        if (drain_nack_q) begin
                            drain_nack_q <= 1'b0;
                            st_q         <= S_DRAIN_TX;
                        end else begin
                            done_pulse_o <= 1'b1;
                            st_q         <= S_IDLE;
                        end
                    end
                end

                S_DRAIN_TX: begin
                    if (!tx_valid) st_q <= S_IDLE;
                end

                S_REC_CLK: begin
                    if (m_ready) st_q <= S_REC_CLK_W;
                end

                S_REC_CLK_W: begin
                    if (m_done) st_q <= S_REC_STOP;
                end

                S_REC_STOP: begin
                    if (m_ready) st_q <= S_REC_STOP_W;
                end

                S_REC_STOP_W: begin
                    if (m_done) begin
                        bus_active_o <= 1'b0;
                        done_pulse_o <= 1'b1;
                        st_q         <= S_IDLE;
                    end
                end

                default: st_q <= S_IDLE;
            endcase
        end
    end

    // Datapath command registers (non-reset: loaded on FIFO pop or decrement)
    always @(posedge clk) begin
        if (tx_pop_load || tx_pop_chain) begin
            cur_cmd_q <= {tx_rdata[11:10], tx_rdata[8:0]};
            rd_rem_q  <= tx_rdata[8] ? tx_rdata[7:0] : 8'd0;
        end else if ((st_q == S_BYTE_W) && m_done && cur_rd && (rd_rem_q != 8'd0)) begin
            rd_rem_q <= rd_rem_q - 8'd1;
        end
    end

    assign busy_o = (st_q != S_IDLE) || (en_i && tx_valid) || m_busy || tx_flush_q;

endmodule
