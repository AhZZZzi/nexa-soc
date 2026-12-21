//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_flash_core.v
//  Module      : nexa_flash_core
//  Description : Portable, glitch-free SPI Flash / SD-card controller engine
//                built around nexa_spi_master and nexa_sync_fifo.
//                Supports:
//                  - Multi-target chip select (NUM_CS = 1..4, e.g. CS0=SPI Flash,
//                    CS1=SD card over SPI) with registered pad outputs.
//                  - TX command FIFO: {CAPTURE, STOP, START, RD, DATA[7:0]}.
//                  - Single-command burst read (RD=1 -> DATA[7:0]+1 = 1..256
//                    bytes) with lossless pause when RX FIFO is full.
//                  - Full-duplex TX+RX capture option (RD=0, CAPTURE=1).
//                  - Manual CS release (cs_rel_i), programmable CPOL/CPHA,
//                    clk divider clamped >= 2, and optional internal loopback.
//  Clock/Reset : clk / rst_n (async assert, active-low); single clock domain.
//  Version     : 1.0
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_flash_core #(
    parameter FIFO_AW  = 2,
    parameter NUM_CS   = 2,
    parameter HAS_LOOP = 1
) (
    input  wire              clk,
    input  wire              rst_n,

    // Control / configuration
    input  wire              en_i,
    input  wire              cpol_i,
    input  wire              cpha_i,
    input  wire              loop_i,
    input  wire [1:0]        cs_sel_i,
    input  wire [15:0]       div_i,
    input  wire              cs_rel_i,
    input  wire              flush_tx_i,
    input  wire              flush_rx_i,

    // TX command FIFO push
    input  wire              tx_wr_i,
    input  wire [11:0]       tx_wdata_i,    // {CAPTURE, STOP, START, RD, DATA[7:0]}

    // RX data FIFO pop / peek
    input  wire              rx_rd_i,
    output wire [7:0]        rx_rdata_o,

    // Status
    output wire              busy_o,
    output wire              cs_active_o,
    output wire              tx_empty_o,
    output wire              tx_full_o,
    output wire              rx_empty_o,
    output wire              rx_full_o,
    output wire [FIFO_AW:0]  tx_count_o,
    output wire [FIFO_AW:0]  rx_count_o,
    output wire              miso_line_o,
    output wire              done_pulse_o,
    output wire              tx_ovr_pulse_o,
    output wire              rx_ovr_pulse_o,

    // External SPI pins (registered, glitch-free)
    output reg               sck_o,
    output reg               mosi_o,
    output reg  [NUM_CS-1:0] cs_n_o,
    input  wire              miso_i
);

    localparam [2:0] F_IDLE     = 3'd0,
                     F_PRE_STOP = 3'd1,
                     F_START    = 3'd2,
                     F_WAIT_RX  = 3'd3,
                     F_XFER     = 3'd4,
                     F_STOP     = 3'd5;

    localparam [2:0] C_START     = 3'd0,
                     C_WRITE     = 3'd1,
                     C_READ_ACK  = 3'd2,
                     C_STOP      = 3'd4;

    wire loop_eff = (HAS_LOOP != 0) ? loop_i : 1'b0;

    // -------------------------------------------------------------------------
    // TX & RX FIFOs (nexa_sync_fifo with safe drain-based flush)
    // -------------------------------------------------------------------------
    localparam [FIFO_AW:0] FIFO_DEPTH = {1'b1, {FIFO_AW{1'b0}}};

    reg         tx_flush_q, rx_flush_q;
    wire        tx_rd_valid;
    reg         tx_rd_ready;
    wire [11:0] tx_rd_data;
    wire        tx_flushing  = tx_flush_q | flush_tx_i;
    wire        rx_flushing  = rx_flush_q | flush_rx_i;
    wire        tx_wr_accept = tx_wr_i && !tx_full_o && !tx_flushing;

    reg         rx_wr_en;
    reg  [7:0]  rx_wr_data;
    wire        rx_rd_valid;
    wire [7:0]  rx_rd_data;
    wire        rx_rd_accept = (rx_rd_i || rx_flushing) && rx_rd_valid;
    wire        tx_pop_w     = tx_rd_ready || (tx_flushing && tx_rd_valid);

    nexa_sync_fifo #(
        .DATA_W (12),
        .ADDR_W (FIFO_AW)
    ) u_tx_fifo (
        .clk        (clk),
        .rst_n      (rst_n),
        .wr_en_i    (tx_wr_accept),
        .wr_data_i  (tx_wdata_i),
        .rd_valid_o (tx_rd_valid),
        .rd_ready_i (tx_pop_w),
        .rd_data_o  (tx_rd_data),
        .count_o    (tx_count_o)
    );

    nexa_sync_fifo #(
        .DATA_W (8),
        .ADDR_W (FIFO_AW)
    ) u_rx_fifo (
        .clk        (clk),
        .rst_n      (rst_n),
        .wr_en_i    (rx_wr_en),
        .wr_data_i  (rx_wr_data),
        .rd_valid_o (rx_rd_valid),
        .rd_ready_i (rx_rd_accept),
        .rd_data_o  (rx_rd_data),
        .count_o    (rx_count_o)
    );

    assign tx_empty_o     = ~tx_rd_valid;
    assign tx_full_o      = (tx_count_o == FIFO_DEPTH);
    assign rx_empty_o     = ~rx_rd_valid;
    assign rx_full_o      = (rx_count_o == FIFO_DEPTH);
    assign rx_rdata_o     = rx_rd_data;
    assign tx_ovr_pulse_o = tx_wr_i && tx_full_o && !tx_flushing;
    assign rx_ovr_pulse_o = rx_wr_en && rx_full_o && !rx_flushing;

    // -------------------------------------------------------------------------
    // Underlying portable SPI byte engine (div_i >= 3 for registered pins +
    // 2-FF MISO sync round-trip margin)
    // -------------------------------------------------------------------------
    wire [15:0] div_eff = (div_i < 16'd3) ? 16'd3 : div_i;

    reg         spi_cmd_valid;
    reg  [2:0]  spi_cmd;
    reg  [7:0]  spi_wdata;
    wire        spi_cmd_ready;
    wire        spi_done;
    wire [7:0]  spi_rdata;
    wire        spi_busy;
    wire        spi_sck_raw;
    wire        spi_mosi_raw;
    wire        spi_cs_n_raw;
    wire        spi_miso_mux;

    assign spi_miso_mux = loop_eff ? spi_mosi_raw : miso_i;
    assign miso_line_o  = miso_i;

    nexa_spi_master u_spi (
        .clk         (clk),
        .rst_n       (rst_n),
        .div_i       (div_eff),
        .cpol_i      (cpol_i),
        .cpha_i      (cpha_i),
        .cmd_valid_i (spi_cmd_valid),
        .cmd_i       (spi_cmd),
        .wdata_i     (spi_wdata),
        .cmd_ready_o (spi_cmd_ready),
        .done_o      (spi_done),
        .rdata_o     (spi_rdata),
        .ack_o       (),
        .busy_o      (spi_busy),
        .sck_o       (spi_sck_raw),
        .mosi_o      (spi_mosi_raw),
        .cs_n_o      (spi_cs_n_raw),
        .miso_i      (spi_miso_mux)
    );

    // -------------------------------------------------------------------------
    // FSM state (reset) & active command datapath (non-reset for lower FF cost)
    // -------------------------------------------------------------------------
    reg [2:0] st_q;
    reg       cs_active_q;
    reg [1:0] cs_slot_q;
    reg       cs_rel_pend_q;
    reg       done_q;

    reg [7:0] cur_data_q;
    reg       cur_rd_q;
    reg       cur_stop_q;
    reg       cur_cap_q;
    reg [7:0] rd_rem_q;

    assign busy_o       = (st_q != F_IDLE) || spi_busy || (en_i && tx_rd_valid && !tx_flushing);
    assign cs_active_o  = cs_active_q;
    assign done_pulse_o = done_q;

    wire need_rx_space = cur_rd_q || cur_cap_q;

    always @(*) begin
        tx_rd_ready   = 1'b0;
        spi_cmd_valid = 1'b0;
        spi_cmd       = C_WRITE;
        spi_wdata     = cur_data_q;
        rx_wr_en      = 1'b0;
        rx_wr_data    = spi_rdata;

        case (st_q)
            F_IDLE: begin
                if (en_i && tx_rd_valid && !tx_flushing)
                    tx_rd_ready = 1'b1;
            end

            F_PRE_STOP: begin
                if (spi_cmd_ready) begin
                    spi_cmd_valid = 1'b1;
                    spi_cmd       = C_STOP;
                end
            end

            F_START: begin
                if (spi_cmd_ready) begin
                    spi_cmd_valid = 1'b1;
                    spi_cmd       = C_START;
                end
            end

            F_WAIT_RX: begin
                if ((!need_rx_space || (!rx_full_o && !rx_flushing)) && spi_cmd_ready) begin
                    spi_cmd_valid = 1'b1;
                    spi_cmd       = cur_rd_q ? C_READ_ACK : C_WRITE;
                    spi_wdata     = cur_rd_q ? 8'hFF      : cur_data_q;
                end
            end

            F_XFER: begin
                if (spi_done && need_rx_space && !rx_flushing) begin
                    rx_wr_en   = 1'b1;
                    rx_wr_data = spi_rdata;
                end
            end

            F_STOP: begin
                if (spi_cmd_ready) begin
                    spi_cmd_valid = 1'b1;
                    spi_cmd       = C_STOP;
                end
            end

            default: begin
                spi_cmd_valid = 1'b0;
            end
        endcase
    end

    // Datapath registers without async reset
    always @(posedge clk) begin
        if (st_q == F_IDLE && en_i && tx_rd_valid && !tx_flushing) begin
            cur_data_q <= tx_rd_data[7:0];
            cur_rd_q   <= tx_rd_data[8];
            cur_stop_q <= tx_rd_data[10];
            cur_cap_q  <= tx_rd_data[11];
            rd_rem_q   <= tx_rd_data[7:0];
        end else if (st_q == F_XFER && spi_done && cur_rd_q && (rd_rem_q != 8'd0)) begin
            rd_rem_q <= rd_rem_q - 8'd1;
        end
    end

    // Control registers with async reset
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st_q          <= F_IDLE;
            cs_active_q   <= 1'b0;
            cs_slot_q     <= 2'd0;
            cs_rel_pend_q <= 1'b0;
            done_q        <= 1'b0;
            tx_flush_q    <= 1'b0;
            rx_flush_q    <= 1'b0;
        end else begin
            done_q <= 1'b0;

            if (flush_tx_i)
                tx_flush_q <= (tx_count_o > {{FIFO_AW{1'b0}}, 1'b1});
            else if (tx_flush_q && !tx_rd_valid)
                tx_flush_q <= 1'b0;

            if (flush_rx_i)
                rx_flush_q <= (rx_count_o > {{FIFO_AW{1'b0}}, 1'b1});
            else if (rx_flush_q && !rx_rd_valid)
                rx_flush_q <= 1'b0;

            if (cs_rel_i)
                cs_rel_pend_q <= 1'b1;

            case (st_q)
                F_IDLE: begin
                    if (en_i && tx_rd_valid && !tx_flushing) begin
                        if (tx_rd_data[9]) begin
                            // START bit set
                            if (cs_active_q) begin
                                st_q <= F_PRE_STOP;
                            end else begin
                                cs_slot_q <= cs_sel_i;
                                st_q      <= F_START;
                            end
                        end else begin
                            if (!cs_active_q)
                                cs_slot_q <= cs_sel_i;
                            st_q <= F_WAIT_RX;
                        end
                    end else if (cs_rel_pend_q) begin
                        cs_rel_pend_q <= 1'b0;
                        if (cs_active_q)
                            st_q <= F_STOP;
                    end
                end

                F_PRE_STOP: begin
                    if (spi_done) begin
                        cs_active_q <= 1'b0;
                        cs_slot_q   <= cs_sel_i;
                        st_q        <= F_START;
                    end
                end

                F_START: begin
                    if (spi_done) begin
                        cs_active_q <= 1'b1;
                        st_q        <= F_WAIT_RX;
                    end
                end

                F_WAIT_RX: begin
                    if (spi_cmd_valid && spi_cmd_ready)
                        st_q <= F_XFER;
                end

                F_XFER: begin
                    if (spi_done) begin
                        if (cur_rd_q && (rd_rem_q != 8'd0)) begin
                            st_q <= F_WAIT_RX;
                        end else if (cur_stop_q) begin
                            st_q <= F_STOP;
                        end else begin
                            done_q <= 1'b1;
                            st_q   <= F_IDLE;
                        end
                    end
                end

                F_STOP: begin
                    if (spi_done) begin
                        cs_active_q   <= 1'b0;
                        cs_rel_pend_q <= 1'b0;
                        done_q        <= 1'b1;
                        st_q          <= F_IDLE;
                    end
                end

                default: st_q <= F_IDLE;
            endcase
        end
    end

    // Glitch-free registered pad outputs (masked in internal loopback mode)
    integer cs_i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sck_o  <= 1'b0;
            mosi_o <= 1'b0;
            cs_n_o <= {NUM_CS{1'b1}};
        end else begin
            sck_o  <= loop_eff ? cpol_i : spi_sck_raw;
            mosi_o <= loop_eff ? 1'b0   : spi_mosi_raw;
            for (cs_i = 0; cs_i < NUM_CS; cs_i = cs_i + 1) begin
                if (loop_eff || spi_cs_n_raw)
                    cs_n_o[cs_i] <= 1'b1;
                else
                    cs_n_o[cs_i] <= (cs_slot_q != cs_i[1:0]);
            end
        end
    end

endmodule
