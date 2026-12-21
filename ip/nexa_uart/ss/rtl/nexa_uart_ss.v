//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_uart_ss.v
//  Module      : nexa_uart_ss
//  Description : UART sub-system: UART0 (debug), UART1 (MAVLink radio) and
//                UART-GPS behind ONE instance. It speaks the same APB-vector
//                contract as nexa_soc_min (apb_psel_o / apb_pready_i /
//                apb_pslverr_i / apb_prdata_i, one entry per 4 KB slot), so the
//                board top only has to OR its outputs with the other
//                contributions. Slot numbers come from nexa_addr_map.vh
//                (NEXA_APB_UART0 / _UART1 / _UART_GPS): if the map changes,
//                nothing here changes.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.1
//  Notes       : - Only this block's slots are driven; every other slot reads
//                  pready 0, pslverr 0, prdata 0, so OR-ing is safe.
//                - A port turned off with EN_xxx = 0 is not instantiated (no
//                  area). Its slot still answers (pready 1, pslverr 1, data 0)
//                  so the bus never hangs, its TXD is high and RTS not
//                  asserted. Better: also drop it from NEXA_APB_SLOT_EN.
//                - irq_o / dma_*_req_o: bit 0 = UART0, bit 1 = UART1,
//                  bit 2 = UART-GPS. dma_* are level requests, free to leave open.
//                - CLK_HZ and BAUD_xxx set the baud at reset; firmware can
//                  still change it through the BAUD register.
//------------------------------------------------------------------------------
`timescale 1ns/1ps
`include "nexa_addr_map.vh"

module nexa_uart_ss #(
    parameter integer CLK_HZ     = 100_000_000,
    parameter integer BAUD_UART0 = 115200,
    parameter integer BAUD_UART1 = 57600,
    parameter integer BAUD_GPS   = 9600,
    parameter         EN_UART0   = 1,
    parameter         EN_UART1   = 1,
    parameter         EN_GPS     = 1
) (
    input  wire                                clk,
    input  wire                                rst_n,

    // APB from the SoC (same names and widths as the nexa_soc_min ports)
    input  wire [`NEXA_APB_NUM_SLOTS-1:0]      apb_psel_i,
    input  wire                                apb_penable_i,
    input  wire                                apb_pwrite_i,
    input  wire [11:0]                         apb_paddr_i,
    input  wire [31:0]                         apb_pwdata_i,
    input  wire [3:0]                          apb_pstrb_i,
    output wire [`NEXA_APB_NUM_SLOTS-1:0]      apb_pready_o,
    output wire [`NEXA_APB_NUM_SLOTS-1:0]      apb_pslverr_o,
    output wire [`NEXA_APB_NUM_SLOTS*32-1:0]   apb_prdata_o,

    // pads
    input  wire                                uart0_rxd_i,
    output wire                                uart0_txd_o,
    input  wire                                uart1_rxd_i,
    output wire                                uart1_txd_o,
    input  wire                                uart1_cts_n_i,
    output wire                                uart1_rts_n_o,
    input  wire                                gps_rxd_i,
    output wire                                gps_txd_o,

    // interrupts / DMA requests: [0] UART0  [1] UART1  [2] UART-GPS
    output wire [2:0]                          irq_o,
    output wire [2:0]                          dma_rx_req_o,
    output wire [2:0]                          dma_tx_req_o
);

    localparam integer S0 = `NEXA_APB_UART0;
    localparam integer S1 = `NEXA_APB_UART1;
    localparam integer S2 = `NEXA_APB_UART_GPS;

    // per-port responses
    wire [31:0] d0, d1, d2;
    wire        r0, r1, r2;
    wire        e0, e1, e2;

    //--------------------------------------------------------------------------
    // UART0
    //--------------------------------------------------------------------------
    generate
        if (EN_UART0 != 0) begin : g_u0
            nexa_uart0_top #(.CLK_HZ(CLK_HZ), .BAUD(BAUD_UART0)) u_uart0 (
                .clk(clk), .rst_n(rst_n),
                .psel(apb_psel_i[S0]), .penable(apb_penable_i), .pwrite(apb_pwrite_i),
                .paddr(apb_paddr_i), .pwdata(apb_pwdata_i), .pstrb(apb_pstrb_i),
                .prdata(d0), .pready(r0), .pslverr(e0),
                .rxd_i(uart0_rxd_i), .txd_o(uart0_txd_o),
                .irq_o(irq_o[0]),
                .dma_rx_req_o(dma_rx_req_o[0]), .dma_tx_req_o(dma_tx_req_o[0])
            );
        end else begin : g_u0_off
            assign d0 = 32'd0;  assign r0 = 1'b1;  assign e0 = 1'b1;
            assign uart0_txd_o = 1'b1;
            assign irq_o[0] = 1'b0;
            assign dma_rx_req_o[0] = 1'b0;  assign dma_tx_req_o[0] = 1'b0;
        end
    endgenerate

    //--------------------------------------------------------------------------
    // UART1 (with RTS / CTS)
    //--------------------------------------------------------------------------
    generate
        if (EN_UART1 != 0) begin : g_u1
            nexa_uart1_top #(.CLK_HZ(CLK_HZ), .BAUD(BAUD_UART1)) u_uart1 (
                .clk(clk), .rst_n(rst_n),
                .psel(apb_psel_i[S1]), .penable(apb_penable_i), .pwrite(apb_pwrite_i),
                .paddr(apb_paddr_i), .pwdata(apb_pwdata_i), .pstrb(apb_pstrb_i),
                .prdata(d1), .pready(r1), .pslverr(e1),
                .rxd_i(uart1_rxd_i), .txd_o(uart1_txd_o),
                .cts_n_i(uart1_cts_n_i), .rts_n_o(uart1_rts_n_o),
                .irq_o(irq_o[1]),
                .dma_rx_req_o(dma_rx_req_o[1]), .dma_tx_req_o(dma_tx_req_o[1])
            );
        end else begin : g_u1_off
            assign d1 = 32'd0;  assign r1 = 1'b1;  assign e1 = 1'b1;
            assign uart1_txd_o = 1'b1;
            assign uart1_rts_n_o = 1'b1;               // not ready: nothing listens
            assign irq_o[1] = 1'b0;
            assign dma_rx_req_o[1] = 1'b0;  assign dma_tx_req_o[1] = 1'b0;
        end
    endgenerate

    //--------------------------------------------------------------------------
    // UART-GPS
    //--------------------------------------------------------------------------
    generate
        if (EN_GPS != 0) begin : g_u2
            nexa_uart_gps_top #(.CLK_HZ(CLK_HZ), .BAUD(BAUD_GPS)) u_gps (
                .clk(clk), .rst_n(rst_n),
                .psel(apb_psel_i[S2]), .penable(apb_penable_i), .pwrite(apb_pwrite_i),
                .paddr(apb_paddr_i), .pwdata(apb_pwdata_i), .pstrb(apb_pstrb_i),
                .prdata(d2), .pready(r2), .pslverr(e2),
                .rxd_i(gps_rxd_i), .txd_o(gps_txd_o),
                .irq_o(irq_o[2]),
                .dma_rx_req_o(dma_rx_req_o[2]), .dma_tx_req_o(dma_tx_req_o[2])
            );
        end else begin : g_u2_off
            assign d2 = 32'd0;  assign r2 = 1'b1;  assign e2 = 1'b1;
            assign gps_txd_o = 1'b1;
            assign irq_o[2] = 1'b0;
            assign dma_rx_req_o[2] = 1'b0;  assign dma_tx_req_o[2] = 1'b0;
        end
    endgenerate

    //--------------------------------------------------------------------------
    // Place the three responses into their slots; everything else stays 0
    //--------------------------------------------------------------------------
    reg [`NEXA_APB_NUM_SLOTS-1:0]    rdy_v, err_v;
    reg [`NEXA_APB_NUM_SLOTS*32-1:0] dat_v;

    always @* begin
        rdy_v = {`NEXA_APB_NUM_SLOTS{1'b0}};
        err_v = {`NEXA_APB_NUM_SLOTS{1'b0}};
        dat_v = {(`NEXA_APB_NUM_SLOTS*32){1'b0}};
        rdy_v[S0] = r0;  err_v[S0] = e0;  dat_v[S0*32 +: 32] = d0;
        rdy_v[S1] = r1;  err_v[S1] = e1;  dat_v[S1*32 +: 32] = d1;
        rdy_v[S2] = r2;  err_v[S2] = e2;  dat_v[S2*32 +: 32] = d2;
    end

    assign apb_pready_o  = rdy_v;
    assign apb_pslverr_o = err_v;
    assign apb_prdata_o  = dat_v;

endmodule
