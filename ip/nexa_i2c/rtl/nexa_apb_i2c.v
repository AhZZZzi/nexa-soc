//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_apb_i2c.v
//  Module      : nexa_apb_i2c
//  Description : APB I2C master controller (APB slot NEXA_APB_I2C, 0x4001_5000).
//                Supports standard/fast I2C transfers for UAV sensors (baro,
//                mag, ToF), repeated START, clock stretching, TX/RX FIFOs,
//                auto-STOP + TX flush on NACK, 9-clock bus recovery, SCL
//                timeout monitor, internal digital loopback, and PLIC IRQ.
//  Clock/Reset : clk / rst_n (async assert, active-low); single clock domain.
//  Version     : 1.0
//  Parameters  : CLK_HZ    system clock frequency in Hz (derives 400 kHz DIV)
//                FIFO_AW   TX & RX FIFO depth = 2^FIFO_AW (2..6, default 3)
//                HAS_TMO   1 = SCL timeout monitor, 0 = omit (~25 FFs saved)
//                HAS_LOOP  1 = internal loopback mode, 0 = omit
//
//  Register map (word offsets from slot base, byte strobes honoured on RW)
//    0x000 CTRL       RW  [0] EN (reset 0)  [1] AUTO_STOP_NACK (reset 1)
//                         [2] LOOP (reset 0)
//                     W1P [3] BUS_REC (9 SCL clocks + STOP when idle)
//                         [4] FLUSH_TX  [5] FLUSH_RX (self-clearing, reads 0)
//    0x004 STATUS     RO  [0] BUSY  [1] BUS_ACTIVE  [2] TX_EMPTY  [3] TX_FULL
//                         [4] RX_EMPTY  [5] RX_FULL  [6] SCL_LINE  [7] SDA_LINE
//                     W1C [8] DONE  [9] NACK_ERR  [10] TMO_ERR
//                         [11] TX_OVR  [12] RX_OVR
//                     RO  [13] TX_DONE_LVL (EN & ~BUSY & TX_EMPTY)
//    0x008 IRQ_EN     RW  [0] DONE  [1] NACK_ERR  [2] TMO_ERR
//                         [3] RX_THR  [4] TX_THR  [5] TX_OVR  [6] RX_OVR
//    0x00C IRQ_MASKED RO  masked interrupt bits (same bit layout as IRQ_EN)
//    0x010 CMD_DATA   W   push TX command: [7:0] DATA  [8] RD  [9] START
//                         [10] STOP  [11] NACK
//                     R   pop RX FIFO: [7:0] DATA, [31] RX_EMPTY
//    0x014 RX_PEEK    RO  [7:0] oldest RX byte without popping, [31] RX_EMPTY
//    0x018 CLK_DIV    RW  [15:0] DIV: f_scl = f_clk / (4 * (max(DIV,3) + 1))
//    0x01C TMO_CFG    RW  [15:0] TMO_LIMIT in 256-clk ticks (0 = off)
//    0x020 FIFO_CTRL  RW  [7:0] RX_TRIG (reset 1)  [15:8] TX_TRIG (reset 0)
//    0x024 FIFO_LVL   RO  [7:0] TX_CNT  [15:8] RX_CNT
//    0xF00 ID         RO  [31:16]=0x4932 'I2', [15:8]=1 (minor), [7:0]=1 (major)
//    0xF04 CAP        RO  [7:0]=FIFO_AW, [8]=HAS_TMO, [9]=HAS_LOOP,
//                         [31:16]=DIV_RESET
//
//  Notes       : - Unmapped / unaligned address or write to RO -> PSLVERR.
//                - Open-drain pins (scl_oe_o/sda_oe_o = 1 pulls line LOW).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_apb_i2c #(
    parameter CLK_HZ   = 50_000_000,
    parameter FIFO_AW  = 3,
    parameter HAS_TMO  = 1,
    parameter HAS_LOOP = 1
) (
    input  wire            clk,
    input  wire            rst_n,

    // APB slave
    input  wire            psel,
    input  wire            penable,
    input  wire            pwrite,
    input  wire [11:0]     paddr,
    input  wire [31:0]     pwdata,
    input  wire [3:0]      pstrb,
    output wire [31:0]     prdata,
    output wire            pready,
    output wire            pslverr,

    // Open-drain I2C pins (no tri-state inside RTL)
    output wire            scl_oe_o,
    output wire            sda_oe_o,
    input  wire            scl_i,
    input  wire            sda_i,

    // Interrupt -> PLIC
    output wire            irq_o
);

`ifndef SYNTHESIS
    initial begin
        if (FIFO_AW < 2 || FIFO_AW > 6)
            $display("nexa_apb_i2c: FIFO_AW must be 2..6");
    end
`endif

    //==========================================================================
    // Constants
    //==========================================================================
    localparam integer DIV_CALC = ((CLK_HZ + 1599999) / 1600000) - 1;
    localparam [15:0]  DIV_RST  = (DIV_CALC < 3) ? 16'd3 : DIV_CALC[15:0];

    localparam [7:0]   CAP_FAW  = FIFO_AW[7:0];
    localparam         CAP_TMO  = (HAS_TMO  != 0);
    localparam         CAP_LOOP = (HAS_LOOP != 0);

    localparam [11:0]  A_CTRL       = 12'h000,
                       A_STATUS     = 12'h004,
                       A_IRQ_EN     = 12'h008,
                       A_IRQ_MASKED = 12'h00C,
                       A_CMD_DATA   = 12'h010,
                       A_RX_PEEK    = 12'h014,
                       A_CLK_DIV    = 12'h018,
                       A_TMO_CFG    = 12'h01C,
                       A_FIFO_CTRL  = 12'h020,
                       A_FIFO_LVL   = 12'h024,
                       A_ID         = 12'hF00,
                       A_CAP        = 12'hF04;

    //==========================================================================
    // APB register front-end (zero wait-state, registered outputs)
    //==========================================================================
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

    wire        addr_aligned = (reg_addr[1:0] == 2'b00);
    wire [11:0] addr_w       = {reg_addr[11:2], 2'b00};

    //==========================================================================
    // Registers & state
    //==========================================================================
    reg        en_q, auto_stop_nack_q, loop_q;
    reg [6:0]  irq_en_q;
    reg        st_done_q, st_nack_q, st_tmo_q, st_tx_ovr_q, st_rx_ovr_q;
    reg [15:0] div_q, tmo_q;
    reg [FIFO_AW:0] rx_trig_q, tx_trig_q;

    wire               busy_w, bus_active_w, scl_line_w, sda_line_w;
    wire               tx_full_w, tx_empty_w, rx_full_w, rx_empty_w;
    wire [FIFO_AW:0]   tx_cnt_w, rx_cnt_w;
    wire [7:0]         rx_rdata_w;
    wire               done_p, nack_p, tmo_p, tx_ovr_p, rx_ovr_p;

    wire [7:0]         tx_cnt_u8  = {{(7-FIFO_AW){1'b0}}, tx_cnt_w};
    wire [7:0]         rx_cnt_u8  = {{(7-FIFO_AW){1'b0}}, rx_cnt_w};
    wire [7:0]         tx_trig_u8 = {{(7-FIFO_AW){1'b0}}, tx_trig_q};
    wire [7:0]         rx_trig_u8 = {{(7-FIFO_AW){1'b0}}, rx_trig_q};

    // Control strobes (1-cycle pulses during APB ACCESS phase)
    wire wr_ctrl     = reg_wr && addr_aligned && (addr_w == A_CTRL);
    wire wr_cmd_data = reg_wr && addr_aligned && (addr_w == A_CMD_DATA) && reg_wstrb[0];
    wire rd_cmd_data = reg_rd && addr_aligned && (addr_w == A_CMD_DATA);

    wire bus_rec_p   = wr_ctrl && reg_wstrb[0] && reg_wdata[3];
    wire flush_tx_p  = wr_ctrl && reg_wstrb[0] && reg_wdata[4];
    wire flush_rx_p  = wr_ctrl && reg_wstrb[0] && reg_wdata[5];

    wire [11:0] tx_cmd_w = {
        reg_wstrb[1] ? reg_wdata[11:8] : 4'b0000,
        reg_wdata[7:0]
    };

    //==========================================================================
    // Core instantiation
    //==========================================================================
    nexa_i2c_core #(
        .FIFO_AW(FIFO_AW),
        .HAS_TMO(HAS_TMO),
        .HAS_LOOP(HAS_LOOP)
    ) u_core (
        .clk(clk),
        .rst_n(rst_n),
        .en_i(en_q),
        .auto_stop_nack_i(auto_stop_nack_q),
        .loop_i(loop_q),
        .bus_rec_i(bus_rec_p),
        .flush_tx_i(flush_tx_p),
        .flush_rx_i(flush_rx_p),
        .div_i(div_q),
        .tmo_limit_i((HAS_TMO != 0) ? tmo_q : 16'd0),
        .tx_push_i(wr_cmd_data),
        .tx_cmd_i(tx_cmd_w),
        .tx_full_o(tx_full_w),
        .tx_empty_o(tx_empty_w),
        .tx_count_o(tx_cnt_w),
        .tx_ovr_pulse_o(tx_ovr_p),
        .rx_pop_i(rd_cmd_data),
        .rx_rdata_o(rx_rdata_w),
        .rx_full_o(rx_full_w),
        .rx_empty_o(rx_empty_w),
        .rx_count_o(rx_cnt_w),
        .rx_ovr_pulse_o(rx_ovr_p),
        .busy_o(busy_w),
        .bus_active_o(bus_active_w),
        .scl_line_o(scl_line_w),
        .sda_line_o(sda_line_w),
        .done_pulse_o(done_p),
        .nack_pulse_o(nack_p),
        .tmo_pulse_o(tmo_p),
        .scl_oe_o(scl_oe_o),
        .sda_oe_o(sda_oe_o),
        .scl_i(scl_i),
        .sda_i(sda_i)
    );

    //==========================================================================
    // Interrupt aggregation (registered output for clean SoC timing)
    //==========================================================================
    wire rx_thr_lvl = (rx_cnt_w >= rx_trig_q);
    wire tx_thr_lvl = en_q && (tx_cnt_w <= tx_trig_q);

    wire [6:0] raw_irq = {
        st_rx_ovr_q,
        st_tx_ovr_q,
        tx_thr_lvl,
        rx_thr_lvl,
        st_tmo_q,
        st_nack_q,
        st_done_q
    };
    wire [6:0] masked_irq = raw_irq & irq_en_q;

    reg irq_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) irq_q <= 1'b0;
        else        irq_q <= |masked_irq;
    end
    assign irq_o = irq_q;

    //==========================================================================
    // Register writes & sticky W1C flags
    //==========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            en_q             <= 1'b0;
            auto_stop_nack_q <= 1'b1;
            loop_q           <= 1'b0;
            irq_en_q         <= 7'd0;
            st_done_q        <= 1'b0;
            st_nack_q        <= 1'b0;
            st_tmo_q         <= 1'b0;
            st_tx_ovr_q      <= 1'b0;
            st_rx_ovr_q      <= 1'b0;
            div_q            <= DIV_RST;
            tmo_q            <= 16'd0;
            rx_trig_q        <= {{FIFO_AW{1'b0}}, 1'b1};
            tx_trig_q        <= {(FIFO_AW+1){1'b0}};
        end else begin
            // Sticky status clears (W1C) and sets
            if (reg_wr && addr_aligned && (addr_w == A_STATUS) && reg_wstrb[1]) begin
                if (reg_wdata[8])  st_done_q   <= 1'b0;
                if (reg_wdata[9])  st_nack_q   <= 1'b0;
                if (reg_wdata[10]) st_tmo_q    <= 1'b0;
                if (reg_wdata[11]) st_tx_ovr_q <= 1'b0;
                if (reg_wdata[12]) st_rx_ovr_q <= 1'b0;
            end
            if (done_p)               st_done_q   <= 1'b1;
            if (nack_p)               st_nack_q   <= 1'b1;
            if (tmo_p && CAP_TMO)     st_tmo_q    <= 1'b1;
            if (tx_ovr_p)             st_tx_ovr_q <= 1'b1;
            if (rx_ovr_p)             st_rx_ovr_q <= 1'b1;

            if (reg_wr && addr_aligned) begin
                case (addr_w)
                    A_CTRL: begin
                        if (reg_wstrb[0]) begin
                            en_q             <= reg_wdata[0];
                            auto_stop_nack_q <= reg_wdata[1];
                            if (CAP_LOOP) loop_q <= reg_wdata[2];
                        end
                    end
                    A_IRQ_EN: begin
                        if (reg_wstrb[0]) irq_en_q <= reg_wdata[6:0];
                    end
                    A_CLK_DIV: begin
                        if (reg_wstrb[0]) div_q[7:0]  <= reg_wdata[7:0];
                        if (reg_wstrb[1]) div_q[15:8] <= reg_wdata[15:8];
                    end
                    A_TMO_CFG: begin
                        if (CAP_TMO) begin
                            if (reg_wstrb[0]) tmo_q[7:0]  <= reg_wdata[7:0];
                            if (reg_wstrb[1]) tmo_q[15:8] <= reg_wdata[15:8];
                        end
                    end
                    A_FIFO_CTRL: begin
                        if (reg_wstrb[0]) rx_trig_q <= reg_wdata[FIFO_AW:0];
                        if (reg_wstrb[1]) tx_trig_q <= reg_wdata[8+FIFO_AW:8];
                    end
                    default: ;
                endcase
            end
        end
    end

    //==========================================================================
    // Combinational read mux & error decode (sampled by u_regif in SETUP)
    //==========================================================================
    wire [31:0] ctrl_img = {29'd0, CAP_LOOP ? loop_q : 1'b0, auto_stop_nack_q, en_q};
    wire [31:0] stat_img = {
        18'd0,
        (en_q & ~busy_w & tx_empty_w),
        st_rx_ovr_q, st_tx_ovr_q,
        CAP_TMO ? st_tmo_q : 1'b0,
        st_nack_q, st_done_q,
        sda_line_w, scl_line_w,
        rx_full_w, rx_empty_w,
        tx_full_w, tx_empty_w,
        bus_active_w, busy_w
    };
    wire [31:0] rx_img = {rx_empty_w, 23'd0, rx_empty_w ? 8'd0 : rx_rdata_w};

    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;

        if (!addr_aligned) begin
            reg_err = 1'b1;
        end else begin
            case (addr_w)
                A_CTRL:       reg_rdata = ctrl_img;
                A_STATUS:     reg_rdata = stat_img;
                A_IRQ_EN:     reg_rdata = {25'd0, irq_en_q};
                A_IRQ_MASKED: begin
                    reg_rdata = {25'd0, masked_irq};
                    reg_err   = reg_pwrite;
                end
                A_CMD_DATA:   reg_rdata = rx_img;
                A_RX_PEEK: begin
                    reg_rdata = rx_img;
                    reg_err   = reg_pwrite;
                end
                A_CLK_DIV:    reg_rdata = {16'd0, div_q};
                A_TMO_CFG:    reg_rdata = {16'd0, CAP_TMO ? tmo_q : 16'd0};
                A_FIFO_CTRL:  reg_rdata = {16'd0, tx_trig_u8, rx_trig_u8};
                A_FIFO_LVL: begin
                    reg_rdata = {16'd0, rx_cnt_u8, tx_cnt_u8};
                    reg_err   = reg_pwrite;
                end
                A_ID: begin
                    reg_rdata = 32'h4932_0101;
                    reg_err   = reg_pwrite;
                end
                A_CAP: begin
                    reg_rdata = {DIV_RST, 6'd0, CAP_LOOP, CAP_TMO, CAP_FAW};
                    reg_err   = reg_pwrite;
                end
                default: reg_err = 1'b1;
            endcase
        end
    end

    /* verilator lint_off UNUSEDSIGNAL */
    wire _unused_ok = &{1'b0, reg_wdata[31:16], reg_wstrb[3:2]};
    /* verilator lint_on UNUSEDSIGNAL */

endmodule
