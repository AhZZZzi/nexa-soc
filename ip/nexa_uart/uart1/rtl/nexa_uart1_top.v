//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_uart1_top.v
//  Module      : nexa_uart1_top
//  Description : UART1: MAVLink radio. Deep FIFO (64) and RTS/CTS so the CPU can be
//                late without losing bytes of a packet.
//                Thin wrapper around the shared core nexa_apb_uart
//                (ip/nexa_uart/core): it only fixes the parameters of this port and
//                hides the pins this port does not use. No extra logic.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.1
//  Notes       : APB slot 6 (0x4000_6000). Register map: see nexa_apb_uart.v.
//                Reset baud is computed from CLK_HZ / BAUD at elaboration:
//                  total = round(CLK_HZ / BAUD) = 16*DIV + FRAC
//                so a different clock needs only the CLK_HZ parameter.
//                FIFO 64, RTS stops the radio when 4 entries are left, CTRL reset = 0 (firmware enables).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_uart1_top #(
    parameter integer CLK_HZ = 100_000_000,
    parameter integer BAUD   = 57600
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

    // pads
    input  wire         rxd_i,
    output wire         txd_o,
    input  wire         cts_n_i,         // active low
    output wire         rts_n_o,         // active low

    // interrupt -> PLIC
    output wire         irq_o,

    // DMA request hooks (level), leave open until a DMA uses them
    output wire         dma_rx_req_o,
    output wire         dma_tx_req_o
);

    localparam [31:0] TOTAL  = (CLK_HZ + BAUD / 2) / BAUD;      // = 16*DIV + FRAC
    localparam [15:0] DIV_X  = TOTAL[19:4];
    localparam [3:0]  FRAC_X = TOTAL[3:0];

    nexa_apb_uart #(
        .FIFO_ADDR_W(6),
        .DIV_W(16),
        .SYNC_STAGES(2),
        .RX_MAJORITY(1),
        .HAS_FLOW(1),
        .RTS_MARGIN(4),
        .DIV_RESET(DIV_X),
        .FRAC_RESET(FRAC_X),
        .CTRL_RESET(6'd0)
    ) u_uart (
        .clk(clk), .rst_n(rst_n),
        .psel(psel), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata), .pready(pready), .pslverr(pslverr),
        .rxd_i(rxd_i), .txd_o(txd_o),
        .cts_n_i(cts_n_i), .rts_n_o(rts_n_o),
        .irq_o(irq_o),
        .dma_rx_req_o(dma_rx_req_o), .dma_tx_req_o(dma_tx_req_o)
    );

endmodule
