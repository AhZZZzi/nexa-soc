//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_pwrclk_slot.v
//  Module      : nexa_pwrclk_slot
//  Description : Plug-in wrapper that places nexa_apb_pwrclk on APB slot 23.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_pwrclk_slot #(
    parameter NUM_SLOTS   = 32,
    parameter SLOT        = 23,           // NEXA_APB_PWRCLK
    parameter NUM_CLK     = 16,
    parameter NUM_PD      = 4,
    parameter HAS_ICG     = 0,
    parameter HAS_CLK_MUX = 0,
    parameter HAS_PLL     = 1,
    parameter HAS_PWR_SEQ = 1,
    parameter HAS_SUB_RST = 1
) (
    input  wire                     clk,
    input  wire                     rst_n,

    input  wire [NUM_SLOTS-1:0]     apb_psel_i,
    input  wire                     apb_penable_i,
    input  wire                     apb_pwrite_i,
    input  wire [11:0]              apb_paddr_i,
    input  wire [31:0]              apb_pwdata_i,
    input  wire [3:0]               apb_pstrb_i,

    output wire [NUM_SLOTS-1:0]     apb_pready_o,
    output wire [NUM_SLOTS-1:0]     apb_pslverr_o,
    output wire [NUM_SLOTS*32-1:0]  apb_prdata_o,

    input  wire                     pll_clk_i,
    input  wire                     pll_lock_i,
    output wire                     pll_en_o,
    output wire                     pll_bypass_o,
    output wire [31:0]              pll_cfg_o,

    output wire                     sys_clk_o,
    input  wire [NUM_CLK-1:0]       wake_en_i,
    output wire [NUM_CLK-1:0]       clk_en_o,
    output wire [NUM_CLK-1:0]       gclk_o,

    input  wire [NUM_PD-1:0]        pwr_ack_i,
    output wire [NUM_PD-1:0]        pwr_sw_o,
    output wire [NUM_PD-1:0]        pwr_iso_o,
    output wire [NUM_PD-1:0]        pwr_ret_o,
    output wire [NUM_PD-1:0]        pd_on_o,

    input  wire                     wdt_rst_req_i,
    input  wire                     dbg_sys_rst_i,
    input  wire                     wake_evt_i,
    output wire                     sw_rst_o,
    output wire [NUM_CLK-1:0]       sub_rst_n_o,
    output wire                     sleep_o,
    output wire                     irq_o
);

    wire [31:0] prdata;
    wire        pready, pslverr;

    nexa_apb_pwrclk #(
        .NUM_CLK(NUM_CLK),
        .NUM_PD(NUM_PD),
        .HAS_ICG(HAS_ICG),
        .HAS_CLK_MUX(HAS_CLK_MUX),
        .HAS_PLL(HAS_PLL),
        .HAS_PWR_SEQ(HAS_PWR_SEQ),
        .HAS_SUB_RST(HAS_SUB_RST)
    ) u_pwrclk (
        .clk(clk), .rst_n(rst_n),
        .psel(apb_psel_i[SLOT]), .penable(apb_penable_i), .pwrite(apb_pwrite_i),
        .paddr(apb_paddr_i), .pwdata(apb_pwdata_i), .pstrb(apb_pstrb_i),
        .prdata(prdata), .pready(pready), .pslverr(pslverr),
        .pll_clk_i(pll_clk_i), .pll_lock_i(pll_lock_i),
        .pll_en_o(pll_en_o), .pll_bypass_o(pll_bypass_o), .pll_cfg_o(pll_cfg_o),
        .sys_clk_o(sys_clk_o), .wake_en_i(wake_en_i),
        .clk_en_o(clk_en_o), .gclk_o(gclk_o),
        .pwr_ack_i(pwr_ack_i), .pwr_sw_o(pwr_sw_o), .pwr_iso_o(pwr_iso_o),
        .pwr_ret_o(pwr_ret_o), .pd_on_o(pd_on_o),
        .wdt_rst_req_i(wdt_rst_req_i), .dbg_sys_rst_i(dbg_sys_rst_i),
        .wake_evt_i(wake_evt_i),
        .sw_rst_o(sw_rst_o), .sub_rst_n_o(sub_rst_n_o),
        .sleep_o(sleep_o), .irq_o(irq_o)
    );

    assign apb_pready_o  = {{(NUM_SLOTS-1){1'b0}}, pready}  << SLOT;
    assign apb_pslverr_o = {{(NUM_SLOTS-1){1'b0}}, pslverr} << SLOT;
    assign apb_prdata_o  = {{(NUM_SLOTS*32-32){1'b0}}, prdata} << (SLOT*32);

endmodule
