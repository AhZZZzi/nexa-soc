//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_apb_flash.v
//  Module      : nexa_apb_flash
//  Description : APB SPI Flash / SD-card controller (APB slot NEXA_APB_FLASH,
//                0x4000_D000). Wraps nexa_flash_core with standard APB regif,
//                programmable thresholds, sticky W1C status flags, multi-CS
//                support (CS0=SPI Boot Flash, CS1=SD card over SPI), and PLIC IRQ.
//  Clock/Reset : clk / rst_n (async assert, active-low); single clock domain.
//  Version     : 1.0
//  Parameters  : CLK_HZ    system clock frequency in Hz (derives ~8.33 MHz DIV)
//                FIFO_AW   TX & RX FIFO depth = 2^FIFO_AW (2..6, default 2 = 4 entries)
//                NUM_CS    chip-select count (1..4, default 2)
//                HAS_LOOP  1 = internal loopback mode, 0 = omit
//
//  Register map (word offsets from slot base, byte strobes honoured on RW)
//    0x000 CTRL       RW  [0] EN (reset 0)  [1] CPOL (0)  [2] CPHA (0)
//                         [3] LOOP (0)
//                     W1P [4] CS_REL (release active CS when idle)
//                         [5] FLUSH_TX  [6] FLUSH_RX (self-clearing, reads 0)
//                     RW  [9:8] CS_SEL (target CS index 0..NUM_CS-1, reset 0)
//    0x004 STATUS     RO  [0] BUSY  [1] CS_ACTIVE  [2] TX_EMPTY  [3] TX_FULL
//                         [4] RX_EMPTY  [5] RX_FULL  [6] MISO_LINE
//                         [7] TX_DONE_LVL (EN & ~BUSY & TX_EMPTY & ~CS_ACTIVE)
//                     W1C [8] DONE  [9] TX_OVR  [10] RX_OVR
//    0x008 IRQ_EN     RW  [0] DONE  [1] RX_THR  [2] TX_THR  [3] TX_OVR
//                         [4] RX_OVR
//    0x00C IRQ_MASKED RO  masked interrupt bits (same bit layout as IRQ_EN)
//    0x010 CMD_DATA   W   push TX command: [7:0] DATA (or N-1 when RD=1)
//                         [8] RD  [9] START  [10] STOP  [11] CAPTURE
//                     R   pop RX FIFO: [7:0] DATA, [31] RX_EMPTY
//    0x014 RX_PEEK    RO  [7:0] oldest RX byte without popping, [31] RX_EMPTY
//    0x018 CLK_DIV    RW  [15:0] DIV: f_sck = f_clk / (2 * (max(DIV,2) + 1))
//    0x01C FIFO_CTRL  RW  [7:0] RX_TRIG (reset 1)  [15:8] TX_TRIG (reset 0)
//    0x020 FIFO_LVL   RO  [7:0] TX_CNT  [15:8] RX_CNT
//    0xF00 ID         RO  [31:16]=0x464C 'FL', [15:8]=1 (minor), [7:0]=1 (major)
//    0xF04 CAP        RO  [7:0]=FIFO_AW, [11:8]=NUM_CS, [12]=HAS_LOOP,
//                         [31:16]=DIV_RESET
//
//  Notes       : - Unmapped / unaligned address or write to RO -> PSLVERR.
//                - External SPI pins are registered glitch-free outputs.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_apb_flash #(
    parameter CLK_HZ   = 50_000_000,
    parameter FIFO_AW  = 2,
    parameter NUM_CS   = 2,
    parameter HAS_LOOP = 1
) (
    input  wire              clk,
    input  wire              rst_n,

    // APB slave
    input  wire              psel,
    input  wire              penable,
    input  wire              pwrite,
    input  wire [11:0]       paddr,
    input  wire [31:0]       pwdata,
    input  wire [3:0]        pstrb,
    output wire [31:0]       prdata,
    output wire              pready,
    output wire              pslverr,

    // External SPI pins
    output wire              sck_o,
    output wire              mosi_o,
    output wire [NUM_CS-1:0] cs_n_o,
    input  wire              miso_i,

    // Interrupt -> PLIC
    output wire              irq_o
);

`ifndef SYNTHESIS
    initial begin
        if (FIFO_AW < 2 || FIFO_AW > 6)
            $display("nexa_apb_flash: FIFO_AW must be 2..6");
        if (NUM_CS < 1 || NUM_CS > 4)
            $display("nexa_apb_flash: NUM_CS must be 1..4");
    end
`endif

    //==========================================================================
    // Constants
    //==========================================================================
    localparam integer DIV_CALC = ((CLK_HZ + 19999999) / 20000000) - 1;
    localparam [15:0]  DIV_RST  = (DIV_CALC < 3) ? 16'd3 : DIV_CALC[15:0];

    localparam [7:0]   CAP_FAW  = FIFO_AW[7:0];
    localparam [3:0]   CAP_NCS  = NUM_CS[3:0];
    localparam         CAP_LOOP = (HAS_LOOP != 0);

    localparam [11:0]  A_CTRL       = 12'h000,
                       A_STATUS     = 12'h004,
                       A_IRQ_EN     = 12'h008,
                       A_IRQ_MASKED = 12'h00C,
                       A_CMD_DATA   = 12'h010,
                       A_RX_PEEK    = 12'h014,
                       A_CLK_DIV    = 12'h018,
                       A_FIFO_CTRL  = 12'h01C,
                       A_FIFO_LVL   = 12'h020,
                       A_ID         = 12'hF00,
                       A_CAP        = 12'hF04;

    localparam [31:0]  IP_ID        = 32'h464C_0101;   // 'FL' v1.1

    //==========================================================================
    // APB register interface
    //==========================================================================
    wire        reg_wr, reg_rd, reg_pwrite;
    wire [11:0] reg_addr;
    wire [31:0] reg_wdata;
    wire [3:0]  reg_be;
    reg  [31:0] reg_rdata;
    reg         reg_err;

    nexa_apb_regif #(
        .ADDR_W (12),
        .DATA_W (32)
    ) u_regif (
        .clk        (clk),
        .rst_n      (rst_n),
        .psel       (psel),
        .penable    (penable),
        .pwrite     (pwrite),
        .paddr      (paddr),
        .pwdata     (pwdata),
        .pstrb      (pstrb),
        .prdata     (prdata),
        .pready     (pready),
        .pslverr    (pslverr),
        .reg_wr     (reg_wr),
        .reg_rd     (reg_rd),
        .reg_pwrite (reg_pwrite),
        .reg_addr   (reg_addr),
        .reg_wdata  (reg_wdata),
        .reg_wstrb  (reg_be),
        .reg_rdata  (reg_rdata),
        .reg_err    (reg_err)
    );

    //==========================================================================
    // Registers
    //==========================================================================
    reg        en_q, cpol_q, cpha_q, loop_q;
    reg [1:0]  cs_sel_q;
    reg [15:0] clk_div_q;
    reg [4:0]        irq_en_q;
    reg [FIFO_AW:0]  rx_trig_q, tx_trig_q;
    reg [2:0]        sticky_q;               // {rx_ovr, tx_ovr, done}

    wire       busy_w, cs_active_w, tx_empty_w, tx_full_w, rx_empty_w, rx_full_w;
    wire       miso_line_w, done_p, tx_ovr_p, rx_ovr_p;
    wire [7:0] rx_byte_w;
    wire [FIFO_AW:0] tx_cnt_w, rx_cnt_w;

    wire [7:0] tx_cnt_u8  = {{(7-FIFO_AW){1'b0}}, tx_cnt_w};
    wire [7:0] rx_cnt_u8  = {{(7-FIFO_AW){1'b0}}, rx_cnt_w};
    wire [7:0] rx_trig_u8 = {{(7-FIFO_AW){1'b0}}, rx_trig_q};
    wire [7:0] tx_trig_u8 = {{(7-FIFO_AW){1'b0}}, tx_trig_q};

    wire cs_rel_p   = reg_wr && (reg_addr == A_CTRL) && reg_be[0] && reg_wdata[4];
    wire flush_tx_p = reg_wr && (reg_addr == A_CTRL) && reg_be[0] && reg_wdata[5];
    wire flush_rx_p = reg_wr && (reg_addr == A_CTRL) && reg_be[0] && reg_wdata[6];

    wire tx_push_p  = reg_wr && (reg_addr == A_CMD_DATA) && reg_be[0];
    wire [11:0] tx_push_data = {
        reg_be[1] ? reg_wdata[11:8] : 4'b0000,
        reg_wdata[7:0]
    };
    wire rx_pop_p   = reg_rd && (reg_addr == A_CMD_DATA);

    wire rx_thr_lvl = (rx_trig_q != {(FIFO_AW+1){1'b0}}) && (rx_cnt_w >= rx_trig_q);
    wire tx_thr_lvl = (tx_cnt_w <= tx_trig_q);
    wire tx_done_lvl = en_q && !busy_w && tx_empty_w && !cs_active_w;

    wire [4:0] irq_raw = {sticky_q[2], sticky_q[1], tx_thr_lvl, rx_thr_lvl, sticky_q[0]};
    wire [4:0] irq_msk = irq_raw & irq_en_q;
    reg        irq_q;
    assign irq_o = irq_q;

    //==========================================================================
    // Flash SPI Core
    //==========================================================================
    nexa_flash_core #(
        .FIFO_AW  (FIFO_AW),
        .NUM_CS   (NUM_CS),
        .HAS_LOOP (HAS_LOOP)
    ) u_core (
        .clk            (clk),
        .rst_n          (rst_n),
        .en_i           (en_q),
        .cpol_i         (cpol_q),
        .cpha_i         (cpha_q),
        .loop_i         (loop_q),
        .cs_sel_i       (cs_sel_q),
        .div_i          (clk_div_q),
        .cs_rel_i       (cs_rel_p),
        .flush_tx_i     (flush_tx_p),
        .flush_rx_i     (flush_rx_p),
        .tx_wr_i        (tx_push_p),
        .tx_wdata_i     (tx_push_data),
        .rx_rd_i        (rx_pop_p),
        .rx_rdata_o     (rx_byte_w),
        .busy_o         (busy_w),
        .cs_active_o    (cs_active_w),
        .tx_empty_o     (tx_empty_w),
        .tx_full_o      (tx_full_w),
        .rx_empty_o     (rx_empty_w),
        .rx_full_o      (rx_full_w),
        .tx_count_o     (tx_cnt_w),
        .rx_count_o     (rx_cnt_w),
        .miso_line_o    (miso_line_w),
        .done_pulse_o   (done_p),
        .tx_ovr_pulse_o (tx_ovr_p),
        .rx_ovr_pulse_o (rx_ovr_p),
        .sck_o          (sck_o),
        .mosi_o         (mosi_o),
        .cs_n_o         (cs_n_o),
        .miso_i         (miso_i)
    );

    //==========================================================================
    // APB read mux & PSLVERR check
    //==========================================================================
    wire [1:0]  cs_sel_clamp = ({30'd0, reg_wdata[9:8]} >= NUM_CS)
                               ? (NUM_CS[1:0] - 2'd1)
                               : reg_wdata[9:8];

    wire unused_apb_upper_w = &{1'b0, reg_wdata[31:16], reg_be[3:2]};

    always @(*) begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;

        if (reg_addr[1:0] != 2'b00) begin
            reg_err = 1'b1;
        end else begin
            case (reg_addr)
                A_CTRL: begin
                    reg_rdata = {22'd0, cs_sel_q, 4'd0,
                                 (HAS_LOOP != 0) ? loop_q : 1'b0,
                                 cpha_q, cpol_q, en_q};
                end
                A_STATUS: begin
                    reg_rdata = {21'd0, sticky_q,
                                 tx_done_lvl, miso_line_w, rx_full_w, rx_empty_w,
                                 tx_full_w, tx_empty_w, cs_active_w, busy_w};
                end
                A_IRQ_EN:     reg_rdata = {27'd0, irq_en_q};
                A_IRQ_MASKED: begin
                    reg_rdata = {27'd0, irq_msk};
                    if (reg_pwrite) reg_err = 1'b1;
                end
                A_CMD_DATA,
                A_RX_PEEK: begin
                    reg_rdata = {rx_empty_w, 23'd0, rx_byte_w};
                    if (reg_pwrite && (reg_addr == A_RX_PEEK)) reg_err = 1'b1;
                end
                A_CLK_DIV:    reg_rdata = {16'd0, clk_div_q};
                A_FIFO_CTRL:  reg_rdata = {16'd0, tx_trig_u8, rx_trig_u8};
                A_FIFO_LVL: begin
                    reg_rdata = {16'd0, rx_cnt_u8, tx_cnt_u8};
                    if (reg_pwrite) reg_err = 1'b1;
                end
                A_ID: begin
                    reg_rdata = IP_ID;
                    if (reg_pwrite) reg_err = 1'b1;
                end
                A_CAP: begin
                    reg_rdata = {DIV_RST, 3'd0, CAP_LOOP, CAP_NCS, CAP_FAW};
                    if (reg_pwrite) reg_err = 1'b1;
                end
                default: reg_err = 1'b1;
            endcase
        end
    end

    //==========================================================================
    // Register writes + sticky status + registered IRQ
    //==========================================================================
    wire [2:0] w1c_mask = (reg_wr && (reg_addr == A_STATUS) && reg_be[1])
                        ? reg_wdata[10:8] : 3'd0;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            en_q      <= 1'b0;
            cpol_q    <= 1'b0;
            cpha_q    <= 1'b0;
            loop_q    <= 1'b0;
            cs_sel_q  <= 2'd0;
            clk_div_q <= DIV_RST;
            irq_en_q  <= 5'd0;
            rx_trig_q <= {{FIFO_AW{1'b0}}, 1'b1};
            tx_trig_q <= {(FIFO_AW+1){1'b0}};
            sticky_q  <= 3'd0;
            irq_q     <= 1'b0;
        end else begin
            sticky_q <= (sticky_q & ~w1c_mask) | {rx_ovr_p, tx_ovr_p, done_p};
            irq_q    <= |irq_msk;

            if (reg_wr && !reg_err) begin
                case (reg_addr)
                    A_CTRL: begin
                        if (reg_be[0]) begin
                            en_q   <= reg_wdata[0];
                            cpol_q <= reg_wdata[1];
                            cpha_q <= reg_wdata[2];
                            if (HAS_LOOP != 0)
                                loop_q <= reg_wdata[3];
                        end
                        if (reg_be[1])
                            cs_sel_q <= cs_sel_clamp;
                    end
                    A_IRQ_EN: begin
                        if (reg_be[0]) irq_en_q <= reg_wdata[4:0];
                    end
                    A_CLK_DIV: begin
                        if (reg_be[0]) clk_div_q[7:0]  <= reg_wdata[7:0];
                        if (reg_be[1]) clk_div_q[15:8] <= reg_wdata[15:8];
                    end
                    A_FIFO_CTRL: begin
                        if (reg_be[0]) rx_trig_q <= reg_wdata[FIFO_AW:0];
                        if (reg_be[1]) tx_trig_q <= reg_wdata[8+FIFO_AW:8];
                    end
                    default: ;
                endcase
            end
        end
    end

endmodule
