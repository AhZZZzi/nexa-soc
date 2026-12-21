//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_debug.v
//  Module      : nexa_debug
//  Description : Hardware Debug Bridge (UART -> AXI4 Master) replacing JTAG
//                for PicoRV32/NEXA-SoC bring-up, memory inspection, firmware
//                upload, and CPU halt/reset control.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Parameters  : ID_W, ADDR_W, DATA_W, CLK_HZ, BAUD_HZ, BIT_DIV_RST (override >0),
//                HAS_BURST (block rd/wr), MAX_BURST (1..256), HAS_CPU_CTRL.
//  Protocol    : 8N1 UART binary packet (SOF = 0x55, ACK = 0xAA, ERR = 0xEE):
//                - 0x01 PING     : [55 01] -> [AA 00 VER CAPS 'N' 'D' 'B' 'G']
//                - 0x02 RD32     : [55 02 A0..A3] -> [AA RESP D0..D3]
//                - 0x03 WR32     : [55 03 STRB A0..A3 D0..D3] -> [AA RESP]
//                - 0x04 RDBLK    : [55 04 LEN_M1 A0..A3] -> [AA LEN_USED D0..Dn RESP_OR]
//                - 0x05 WRBLK    : [55 05 LEN_M1 A0..A3 D0..Dn] -> [AA RESP_OR]
//                - 0x06 CPU_CTL  : [55 06 VAL] ([0]=halt, [1]=sys_rst, [2]=clr_err)
//                                  -> [AA STATUS]
//                - 0x07 CFG_BAUD : [55 07 DIV_L DIV_H] -> [AA 00] (switches after ACK)
//                - 0x08 STATUS   : [55 08] -> [AA STATUS RD_L RD_H WR_L WR_H]
//  Notes       : Pure IEEE 1364-2001 Verilog, ASIC (OpenLane) & FPGA portable.
//                Zero buffer RAM required: burst reads stream directly out of
//                holding register; burst writes issue per-word transactions so
//                crossbar is never stalled waiting for slow UART bytes.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_debug #(
    parameter ID_W         = 4,
    parameter ADDR_W       = 32,
    parameter DATA_W       = 32,
    parameter CLK_HZ       = 50_000_000,
    parameter BAUD_HZ      = 115_200,
    parameter BIT_DIV_RST  = 0,              // if >0, overrides (CLK_HZ/BAUD_HZ)-1
    parameter HAS_BURST    = 1,              // 1 = enable RDBLK / WRBLK
    parameter MAX_BURST    = 64,             // max words per block cmd (1..256)
    parameter HAS_CPU_CTRL = 1,              // 1 = enable CPU halt & sys reset ctl
    parameter HAS_COUNTERS = 1               // 1 = enable 16-bit RD/WR counters in STATUS
) (
    input  wire                  clk,
    input  wire                  rst_n,

    // ---------------- UART debug pins ----------------
    input  wire                  rxd_i,
    output reg                   txd_o,

    // ---------------- AXI4 master interface ----------------
    output wire [ID_W-1:0]       m_awid,
    output wire [ADDR_W-1:0]     m_awaddr,
    output wire [7:0]            m_awlen,
    output wire [2:0]            m_awsize,
    output wire [1:0]            m_awburst,
    output reg                   m_awvalid,
    input  wire                  m_awready,

    output wire [DATA_W-1:0]     m_wdata,
    output wire [(DATA_W/8)-1:0] m_wstrb,
    output wire                  m_wlast,
    output reg                   m_wvalid,
    input  wire                  m_wready,

    input  wire [ID_W-1:0]       m_bid,
    input  wire [1:0]            m_bresp,
    input  wire                  m_bvalid,
    output wire                  m_bready,

    output wire [ID_W-1:0]       m_arid,
    output wire [ADDR_W-1:0]     m_araddr,
    output wire [7:0]            m_arlen,
    output wire [2:0]            m_arsize,
    output wire [1:0]            m_arburst,
    output reg                   m_arvalid,
    input  wire                  m_arready,

    input  wire [ID_W-1:0]       m_rid,
    input  wire [DATA_W-1:0]     m_rdata,
    input  wire [1:0]            m_rresp,
    input  wire                  m_rlast,
    input  wire                  m_rvalid,
    output reg                   m_rready,

    // ---------------- CPU / System sideband ----------------
    input  wire                  cpu_trapped_i,
    input  wire                  bus_err_i,
    output reg                   cpu_halt_req_o,
    output reg                   sys_rst_req_o,
    output wire                  busy_o
);

    localparam integer CALC_DIV    = (BIT_DIV_RST > 0) ? BIT_DIV_RST : ((CLK_HZ / BAUD_HZ) - 1);
    localparam integer CLMP_DIV    = (CALC_DIV < 15) ? 15 : ((CALC_DIV > 65535) ? 65535 : CALC_DIV);
    localparam [15:0]  DEF_BIT_DIV = CLMP_DIV[15:0];
    localparam integer MAX_BST_CL  = (MAX_BURST < 1) ? 1 : ((MAX_BURST > 256) ? 256 : MAX_BURST);
    localparam integer MAX_BST_M1I = MAX_BST_CL - 1;
    localparam [7:0]   MAX_BST_M1  = MAX_BST_M1I[7:0];

    localparam [7:0]   VER_BYTE    = 8'h01;
    localparam [0:0]   HAS_BST     = (HAS_BURST    != 0);
    localparam [0:0]   HAS_CPU     = (HAS_CPU_CTRL != 0);
    localparam [0:0]   HAS_CNT     = (HAS_COUNTERS != 0);
    localparam [7:0]   CAPS_BYTE   = {5'd0, HAS_CNT, HAS_CPU, HAS_BST};

    localparam [7:0]   SOF_BYTE    = 8'h55,
                       ACK_BYTE    = 8'hAA,
                       ERR_BYTE    = 8'hEE;

    localparam [7:0]   OP_PING     = 8'h01,
                       OP_RD32     = 8'h02,
                       OP_WR32     = 8'h03,
                       OP_RDBLK    = 8'h04,
                       OP_WRBLK    = 8'h05,
                       OP_CPU_CTL  = 8'h06,
                       OP_CFG_BAUD = 8'h07,
                       OP_STATUS   = 8'h08;

    //==========================================================================
    // 2-stage RXD synchronizer (inverted so reset=0 means idle-high line=1)
    //==========================================================================
    wire rxd_inv_sync;
    nexa_cdc_sync #(.WIDTH(1), .STAGES(2)) u_rxd_sync (
        .clk(clk), .rst_n(rst_n), .d_i(~rxd_i), .q_o(rxd_inv_sync)
    );
    wire rxd_s = ~rxd_inv_sync;

    //==========================================================================
    // UART 8N1 Receiver (16x+ bit-counter oversampling)
    //==========================================================================
    localparam [2:0] RX_IDLE    = 3'd0,
                     RX_START   = 3'd1,
                     RX_DATA    = 3'd2,
                     RX_STOP    = 3'd3,
                     RX_WAIT_HI = 3'd4;

    reg [15:0] bit_div_q;
    reg [2:0]  rx_st_q;
    reg [15:0] rx_cnt_q;
    reg [2:0]  rx_bit_q;
    reg [7:0]  rx_sh_q;
    reg        rx_vld_q;
    reg        rx_fe_q;

    wire [15:0] half_bit_w = {1'b0, bit_div_q[15:1]};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_st_q  <= RX_IDLE;
            rx_bit_q <= 3'd0;
            rx_vld_q <= 1'b0;
            rx_fe_q  <= 1'b0;
        end else begin
            rx_vld_q <= 1'b0;
            case (rx_st_q)
                RX_IDLE: begin
                    if (!rxd_s) rx_st_q <= RX_START;
                end

                RX_START: begin
                    if (rx_cnt_q == 16'd0) begin
                        if (!rxd_s) begin
                            rx_bit_q <= 3'd0;
                            rx_st_q  <= RX_DATA;
                        end else begin
                            rx_st_q <= RX_IDLE;
                        end
                    end
                end

                RX_DATA: begin
                    if (rx_cnt_q == 16'd0) begin
                        if (rx_bit_q == 3'd7) rx_st_q <= RX_STOP;
                        else                  rx_bit_q <= rx_bit_q + 3'd1;
                    end
                end

                RX_STOP: begin
                    if (rx_cnt_q == 16'd0) begin
                        rx_vld_q <= 1'b1;
                        rx_fe_q  <= ~rxd_s;
                        rx_st_q  <= rxd_s ? RX_IDLE : RX_WAIT_HI;
                    end
                end

                RX_WAIT_HI: begin
                    if (rxd_s) rx_st_q <= RX_IDLE;
                end

                default: rx_st_q <= RX_IDLE;
            endcase
        end
    end

    always @(posedge clk) begin
        if (rx_st_q == RX_IDLE) begin
            if (!rxd_s) rx_cnt_q <= half_bit_w;
        end else if (rx_cnt_q == 16'd0) begin
            rx_cnt_q <= bit_div_q;
        end else begin
            rx_cnt_q <= rx_cnt_q - 16'd1;
        end

        if ((rx_st_q == RX_DATA) && (rx_cnt_q == 16'd0))
            rx_sh_q <= {rxd_s, rx_sh_q[7:1]};
    end

    //==========================================================================
    // UART 8N1 Transmitter
    //==========================================================================
    localparam [1:0] TX_IDLE  = 2'd0,
                     TX_START = 2'd1,
                     TX_DATA  = 2'd2,
                     TX_STOP  = 2'd3;

    reg [1:0]  tx_st_q;
    reg [15:0] tx_cnt_q;
    reg [2:0]  tx_bit_q;
    reg [7:0]  tx_sh_q;
    reg        tx_go_r;
    reg [7:0]  tx_data_r;

    wire tx_busy_w = (tx_st_q != TX_IDLE);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_st_q  <= TX_IDLE;
            tx_bit_q <= 3'd0;
            txd_o    <= 1'b1;
        end else begin
            case (tx_st_q)
                TX_IDLE: begin
                    txd_o <= 1'b1;
                    if (tx_go_r) begin
                        txd_o   <= 1'b0;
                        tx_st_q <= TX_START;
                    end
                end

                TX_START: begin
                    txd_o <= 1'b0;
                    if (tx_cnt_q == 16'd0) begin
                        tx_bit_q <= 3'd0;
                        txd_o    <= tx_sh_q[0];
                        tx_st_q  <= TX_DATA;
                    end
                end

                TX_DATA: begin
                    if (tx_cnt_q == 16'd0) begin
                        if (tx_bit_q == 3'd7) begin
                            txd_o   <= 1'b1;
                            tx_st_q <= TX_STOP;
                        end else begin
                            tx_bit_q <= tx_bit_q + 3'd1;
                            txd_o    <= tx_sh_q[1];
                        end
                    end
                end

                TX_STOP: begin
                    txd_o <= 1'b1;
                    if (tx_cnt_q == 16'd0)
                        tx_st_q <= TX_IDLE;
                end
            endcase
        end
    end

    always @(posedge clk) begin
        if (tx_st_q == TX_IDLE) begin
            if (tx_go_r) tx_cnt_q <= bit_div_q;
        end else if (tx_cnt_q == 16'd0) begin
            tx_cnt_q <= bit_div_q;
        end else begin
            tx_cnt_q <= tx_cnt_q - 16'd1;
        end

        if ((tx_st_q == TX_IDLE) && tx_go_r)
            tx_sh_q <= tx_data_r;
        else if ((tx_st_q == TX_DATA) && (tx_cnt_q == 16'd0))
            tx_sh_q <= {1'b1, tx_sh_q[7:1]};
    end

    //==========================================================================
    // Debug Command & AXI4 Master FSM
    //==========================================================================
    localparam [4:0] S_SOF         = 5'd0,
                     S_OP          = 5'd1,
                     S_GET_STRB    = 5'd2,
                     S_GET_LEN     = 5'd3,
                     S_GET_ADDR    = 5'd4,
                     S_GET_DATA    = 5'd5,
                     S_GET_VAL     = 5'd6,
                     S_GET_BAUD    = 5'd7,
                     S_AXI_AR_PLAN = 5'd8,
                     S_AXI_AR_WAIT = 5'd9,
                     S_AXI_R_WAIT  = 5'd10,
                     S_AXI_AWW     = 5'd11,
                     S_AXI_B_WAIT  = 5'd12,
                     S_TX_PING     = 5'd13,
                     S_TX_RD32     = 5'd14,
                     S_TX_WR_ACK   = 5'd15,
                     S_TX_RDB_HDR  = 5'd16,
                     S_TX_RDB_DAT  = 5'd17,
                     S_TX_RDB_END  = 5'd18,
                     S_TX_STAT     = 5'd19,
                     S_TX_ERR      = 5'd20,
                     S_BAUD_ACK    = 5'd21,
                     S_BAUD_APPLY  = 5'd22;

    reg [4:0]         st_q;
    reg [7:0]         op_q;
    reg [3:0]         strb_q;
    reg [7:0]         rem_m1_q, beat_rem_q;
    reg [2:0]         idx_q;
    reg [ADDR_W-1:0]  addr_q;
    reg [DATA_W-1:0]  data_q;
    reg [1:0]         resp_q;
    reg               axi_err_q, frame_err_q, bus_err_lat_q;
    reg [15:0]        rd_cnt_q, wr_cnt_q;
    reg [3:0]         sys_rst_cnt_q;

    // 4 KB boundary safe AXI burst sizing (beats up to 16 per AR to be fair on bus)
    wire [9:0]  words_to_4k_m1 = 10'd1023 - addr_q[11:2];
    wire [7:0]  burst_cap16    = (rem_m1_q > 8'd15) ? 8'd15 : rem_m1_q;
    wire [7:0]  ar_beats_m1    = ({2'b00, burst_cap16} <= words_to_4k_m1)
                               ? burst_cap16 : words_to_4k_m1[7:0];

    wire [7:0] status_byte_w = {axi_err_q, frame_err_q, 1'b0, bus_err_lat_q,
                                (sys_rst_cnt_q != 4'd0), HAS_CPU ? cpu_trapped_i : 1'b0,
                                HAS_CPU ? cpu_halt_req_o : 1'b0, 1'b0};

    // Static AXI outputs
    assign m_awid    = {ID_W{1'b0}};
    assign m_awaddr  = addr_q;
    assign m_awlen   = 8'd0;
    assign m_awsize  = 3'b010;
    assign m_awburst = 2'b01;
    assign m_wdata   = data_q;
    assign m_wstrb   = strb_q;
    assign m_wlast   = 1'b1;
    assign m_bready  = 1'b1;

    assign m_arid    = {ID_W{1'b0}};
    assign m_araddr  = addr_q;
    assign m_arlen   = beat_rem_q;
    assign m_arsize  = 3'b010;
    assign m_arburst = 2'b01;

    assign busy_o = (st_q != S_SOF);

    wire [15:0] rd_cnt_w = HAS_CNT ? rd_cnt_q : 16'd0;
    wire [15:0] wr_cnt_w = HAS_CNT ? wr_cnt_q : 16'd0;

    wire _unused_ok = &{1'b0, m_bid, m_rid, m_rlast};

    // Combinational TX launch helper
    always @* begin
        tx_go_r   = 1'b0;
        tx_data_r = 8'd0;
        if (!tx_busy_w) begin
            case (st_q)
                S_TX_PING: begin
                    tx_go_r = 1'b1;
                    case (idx_q)
                        3'd0: tx_data_r = ACK_BYTE;
                        3'd1: tx_data_r = 8'h00;
                        3'd2: tx_data_r = VER_BYTE;
                        3'd3: tx_data_r = CAPS_BYTE;
                        3'd4: tx_data_r = 8'h4E; // 'N'
                        3'd5: tx_data_r = 8'h44; // 'D'
                        3'd6: tx_data_r = 8'h42; // 'B'
                        default: tx_data_r = 8'h47; // 'G'
                    endcase
                end

                S_TX_RD32: begin
                    tx_go_r = 1'b1;
                    case (idx_q)
                        3'd0: tx_data_r = ACK_BYTE;
                        3'd1: tx_data_r = {6'd0, resp_q};
                        3'd2: tx_data_r = data_q[7:0];
                        3'd3: tx_data_r = data_q[15:8];
                        3'd4: tx_data_r = data_q[23:16];
                        default: tx_data_r = data_q[31:24];
                    endcase
                end

                S_TX_WR_ACK: begin
                    tx_go_r   = 1'b1;
                    tx_data_r = (idx_q == 3'd0) ? ACK_BYTE : {6'd0, resp_q};
                end

                S_TX_RDB_HDR: begin
                    tx_go_r   = 1'b1;
                    tx_data_r = (idx_q == 3'd0) ? ACK_BYTE : rem_m1_q;
                end

                S_TX_RDB_DAT: begin
                    tx_go_r = 1'b1;
                    case (idx_q[1:0])
                        2'd0: tx_data_r = data_q[7:0];
                        2'd1: tx_data_r = data_q[15:8];
                        2'd2: tx_data_r = data_q[23:16];
                        2'd3: tx_data_r = data_q[31:24];
                    endcase
                end

                S_TX_RDB_END: begin
                    tx_go_r   = 1'b1;
                    tx_data_r = {6'd0, resp_q};
                end

                S_TX_STAT: begin
                    tx_go_r = 1'b1;
                    case (idx_q)
                        3'd0: tx_data_r = ACK_BYTE;
                        3'd1: tx_data_r = status_byte_w;
                        3'd2: tx_data_r = rd_cnt_w[7:0];
                        3'd3: tx_data_r = rd_cnt_w[15:8];
                        3'd4: tx_data_r = wr_cnt_w[7:0];
                        default: tx_data_r = wr_cnt_w[15:8];
                    endcase
                end

                S_TX_ERR: begin
                    tx_go_r   = 1'b1;
                    tx_data_r = (idx_q == 3'd0) ? ERR_BYTE : op_q;
                end

                S_BAUD_ACK: begin
                    tx_go_r   = 1'b1;
                    tx_data_r = (idx_q == 3'd0) ? ACK_BYTE : 8'h00;
                end

                default: ;
            endcase
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st_q           <= S_SOF;
            op_q           <= 8'd0;
            strb_q         <= 4'hF;
            rem_m1_q       <= 8'd0;
            beat_rem_q     <= 8'd0;
            idx_q          <= 3'd0;
            resp_q         <= 2'd0;
            bit_div_q      <= DEF_BIT_DIV;
            axi_err_q      <= 1'b0;
            frame_err_q    <= 1'b0;
            bus_err_lat_q  <= 1'b0;
            rd_cnt_q       <= 16'd0;
            wr_cnt_q       <= 16'd0;
            cpu_halt_req_o <= 1'b0;
            sys_rst_req_o  <= 1'b0;
            sys_rst_cnt_q  <= 4'd0;
            m_awvalid      <= 1'b0;
            m_wvalid       <= 1'b0;
            m_arvalid      <= 1'b0;
            m_rready       <= 1'b0;
        end else begin
            if (rx_vld_q && rx_fe_q)
                frame_err_q <= 1'b1;
            if (bus_err_i)
                bus_err_lat_q <= 1'b1;

            if (sys_rst_cnt_q != 4'd0) begin
                sys_rst_cnt_q <= sys_rst_cnt_q - 4'd1;
                sys_rst_req_o <= 1'b1;
            end else begin
                sys_rst_req_o <= 1'b0;
            end

            case (st_q)
                S_SOF: begin
                    m_awvalid <= 1'b0;
                    m_wvalid  <= 1'b0;
                    m_arvalid <= 1'b0;
                    m_rready  <= 1'b0;
                    idx_q     <= 3'd0;
                    if (rx_vld_q && !rx_fe_q && (rx_sh_q == SOF_BYTE))
                        st_q <= S_OP;
                end

                S_OP: begin
                    if (rx_vld_q) begin
                        op_q   <= rx_sh_q;
                        idx_q  <= 3'd0;
                        resp_q <= 2'd0;
                        strb_q <= 4'hF;
                        if (rx_fe_q) begin
                            st_q <= S_SOF;
                        end else begin
                            case (rx_sh_q)
                                OP_PING:     st_q <= S_TX_PING;
                                OP_RD32:     st_q <= S_GET_ADDR;
                                OP_WR32:     st_q <= S_GET_STRB;
                                OP_RDBLK,
                                OP_WRBLK:    st_q <= HAS_BST ? S_GET_LEN : S_TX_ERR;
                                OP_CPU_CTL:  st_q <= HAS_CPU ? S_GET_VAL : S_TX_ERR;
                                OP_CFG_BAUD: st_q <= S_GET_BAUD;
                                OP_STATUS:   st_q <= S_TX_STAT;
                                default:     st_q <= S_TX_ERR;
                            endcase
                        end
                    end
                end

                S_GET_STRB: begin
                    if (rx_vld_q) begin
                        strb_q <= rx_sh_q[3:0];
                        idx_q  <= 3'd0;
                        st_q   <= S_GET_ADDR;
                    end
                end

                S_GET_LEN: begin
                    if (rx_vld_q) begin
                        rem_m1_q <= (rx_sh_q > MAX_BST_M1) ? MAX_BST_M1 : rx_sh_q;
                        idx_q    <= 3'd0;
                        st_q     <= S_GET_ADDR;
                    end
                end

                S_GET_ADDR: begin
                    if (rx_vld_q) begin
                        if (idx_q == 3'd3) begin
                            idx_q <= 3'd0;
                            if (op_q == OP_RD32) begin
                                beat_rem_q <= 8'd0;
                                st_q       <= S_AXI_AR_WAIT;
                                m_arvalid  <= 1'b1;
                            end else if (op_q == OP_RDBLK) begin
                                st_q <= S_TX_RDB_HDR;
                            end else begin
                                st_q <= S_GET_DATA;
                            end
                        end else begin
                            idx_q <= idx_q + 3'd1;
                        end
                    end
                end

                S_GET_DATA: begin
                    if (rx_vld_q) begin
                        if (idx_q == 3'd3) begin
                            idx_q     <= 3'd0;
                            m_awvalid <= 1'b1;
                            m_wvalid  <= 1'b1;
                            st_q      <= S_AXI_AWW;
                        end else begin
                            idx_q <= idx_q + 3'd1;
                        end
                    end
                end

                S_GET_VAL: begin
                    if (rx_vld_q) begin
                        cpu_halt_req_o <= rx_sh_q[0];
                        if (rx_sh_q[1]) begin
                            sys_rst_cnt_q <= 4'd8;
                            sys_rst_req_o <= 1'b1;
                        end
                        if (rx_sh_q[2]) begin
                            axi_err_q     <= 1'b0;
                            frame_err_q   <= 1'b0;
                            bus_err_lat_q <= 1'b0;
                        end
                        idx_q <= 3'd0;
                        st_q  <= S_TX_STAT;
                    end
                end

                S_GET_BAUD: begin
                    if (rx_vld_q) begin
                        if (idx_q == 3'd1) begin
                            idx_q <= 3'd0;
                            st_q  <= S_BAUD_ACK;
                        end else begin
                            idx_q <= 3'd1;
                        end
                    end
                end

                // ---- AXI Read path ----
                S_AXI_AR_PLAN: begin
                    beat_rem_q <= ar_beats_m1;
                    m_arvalid  <= 1'b1;
                    st_q       <= S_AXI_AR_WAIT;
                end

                S_AXI_AR_WAIT: begin
                    if (m_arvalid && m_arready) begin
                        m_arvalid <= 1'b0;
                        m_rready  <= 1'b1;
                        st_q      <= S_AXI_R_WAIT;
                    end
                end

                S_AXI_R_WAIT: begin
                    if (m_rvalid && m_rready) begin
                        m_rready <= 1'b0;
                        if (HAS_CNT) rd_cnt_q <= rd_cnt_q + 16'd1;
                        resp_q   <= resp_q | m_rresp;
                        if (m_rresp != 2'b00) axi_err_q <= 1'b1;
                        idx_q <= 3'd0;
                        st_q  <= (op_q == OP_RD32) ? S_TX_RD32 : S_TX_RDB_DAT;
                    end
                end

                // ---- AXI Write path ----
                S_AXI_AWW: begin
                    if (m_awvalid && m_awready) m_awvalid <= 1'b0;
                    if (m_wvalid  && m_wready)  m_wvalid  <= 1'b0;
                    if ((!m_awvalid || m_awready) && (!m_wvalid || m_wready))
                        st_q <= S_AXI_B_WAIT;
                end

                S_AXI_B_WAIT: begin
                    if (m_bvalid) begin
                        if (HAS_CNT) wr_cnt_q <= wr_cnt_q + 16'd1;
                        resp_q   <= resp_q | m_bresp;
                        if (m_bresp != 2'b00) axi_err_q <= 1'b1;
                        if ((op_q == OP_WRBLK) && (rem_m1_q != 8'd0)) begin
                            rem_m1_q <= rem_m1_q - 8'd1;
                            idx_q    <= 3'd0;
                            st_q     <= S_GET_DATA;
                        end else begin
                            idx_q <= 3'd0;
                            st_q  <= S_TX_WR_ACK;
                        end
                    end
                end

                // ---- UART TX Response states ----
                S_TX_PING: begin
                    if (!tx_busy_w) begin
                        if (idx_q == 3'd7) st_q <= S_SOF;
                        else               idx_q <= idx_q + 3'd1;
                    end
                end

                S_TX_RD32: begin
                    if (!tx_busy_w) begin
                        if (idx_q == 3'd5) st_q <= S_SOF;
                        else               idx_q <= idx_q + 3'd1;
                    end
                end

                S_TX_WR_ACK: begin
                    if (!tx_busy_w) begin
                        if (idx_q == 3'd1) st_q <= S_SOF;
                        else               idx_q <= idx_q + 3'd1;
                    end
                end

                S_TX_RDB_HDR: begin
                    if (!tx_busy_w) begin
                        if (idx_q == 3'd1) begin
                            idx_q <= 3'd0;
                            st_q  <= S_AXI_AR_PLAN;
                        end else begin
                            idx_q <= 3'd1;
                        end
                    end
                end

                S_TX_RDB_DAT: begin
                    if (!tx_busy_w) begin
                        if (idx_q == 3'd3) begin
                            idx_q <= 3'd0;
                            if (rem_m1_q == 8'd0) begin
                                st_q <= S_TX_RDB_END;
                            end else if (beat_rem_q == 8'd0) begin
                                rem_m1_q <= rem_m1_q - 8'd1;
                                st_q     <= S_AXI_AR_PLAN;
                            end else begin
                                rem_m1_q   <= rem_m1_q - 8'd1;
                                beat_rem_q <= beat_rem_q - 8'd1;
                                m_rready   <= 1'b1;
                                st_q       <= S_AXI_R_WAIT;
                            end
                        end else begin
                            idx_q <= idx_q + 3'd1;
                        end
                    end
                end

                S_TX_RDB_END: begin
                    if (!tx_busy_w) st_q <= S_SOF;
                end

                S_TX_STAT: begin
                    if (!tx_busy_w) begin
                        if ((idx_q == 3'd5) || ((op_q == OP_CPU_CTL) && (idx_q == 3'd1)))
                            st_q <= S_SOF;
                        else
                            idx_q <= idx_q + 3'd1;
                    end
                end

                S_TX_ERR: begin
                    if (!tx_busy_w) begin
                        if (idx_q == 3'd1) st_q <= S_SOF;
                        else               idx_q <= idx_q + 3'd1;
                    end
                end

                S_BAUD_ACK: begin
                    if (!tx_busy_w) begin
                        if (idx_q == 3'd1) st_q <= S_BAUD_APPLY;
                        else               idx_q <= 3'd1;
                    end
                end

                S_BAUD_APPLY: begin
                    if (!tx_busy_w) begin
                        bit_div_q <= (data_q[15:0] < 16'd15) ? 16'd15 : data_q[15:0];
                        st_q      <= S_SOF;
                    end
                end

                default: st_q <= S_SOF;
            endcase
        end
    end

    //==========================================================================
    // Non-reset datapath registers (reduces async-reset tree fanout)
    //==========================================================================
    always @(posedge clk) begin
        if ((st_q == S_GET_ADDR) && rx_vld_q) begin
            case (idx_q[1:0])
                2'd0: addr_q[7:0]   <= rx_sh_q;
                2'd1: addr_q[15:8]  <= rx_sh_q;
                2'd2: addr_q[23:16] <= rx_sh_q;
                2'd3: addr_q[31:24] <= rx_sh_q;
            endcase
        end else if ((st_q == S_AXI_B_WAIT) && m_bvalid && (op_q == OP_WRBLK) && (rem_m1_q != 8'd0)) begin
            addr_q <= addr_q + 32'd4;
        end else if ((st_q == S_TX_RDB_DAT) && !tx_busy_w && (idx_q == 3'd3) && (rem_m1_q != 8'd0)) begin
            addr_q <= addr_q + 32'd4;
        end

        if ((st_q == S_GET_DATA) && rx_vld_q) begin
            case (idx_q[1:0])
                2'd0: data_q[7:0]   <= rx_sh_q;
                2'd1: data_q[15:8]  <= rx_sh_q;
                2'd2: data_q[23:16] <= rx_sh_q;
                2'd3: data_q[31:24] <= rx_sh_q;
            endcase
        end else if ((st_q == S_GET_BAUD) && rx_vld_q) begin
            if (idx_q == 3'd0) data_q[7:0]  <= rx_sh_q;
            else               data_q[15:8] <= rx_sh_q;
        end else if ((st_q == S_AXI_R_WAIT) && m_rvalid && m_rready) begin
            data_q <= m_rdata;
        end
    end

endmodule
