//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_axil_reg_slice.v
//  Module      : nexa_axil_reg_slice
//  Description : AXI4-Lite register slice, all 5 channels registered.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Notes       : Place at master/slave boundaries to cut long inter-macro
//                paths. BYPASS=1 removes it with no RTL edit.
//------------------------------------------------------------------------------
`timescale 1ns/1ps
module nexa_axil_reg_slice #(
    parameter ADDR_W = 32,
    parameter DATA_W = 32,
    parameter BYPASS = 0
) (
    input  wire                clk,
    input  wire                rst_n,

    input  wire [ADDR_W-1:0]   s_axil_awaddr,
    input  wire [2:0]          s_axil_awprot,
    input  wire                s_axil_awvalid,
    output wire                s_axil_awready,
    input  wire [DATA_W-1:0]   s_axil_wdata,
    input  wire [DATA_W/8-1:0] s_axil_wstrb,
    input  wire                s_axil_wvalid,
    output wire                s_axil_wready,
    output wire [1:0]          s_axil_bresp,
    output wire                s_axil_bvalid,
    input  wire                s_axil_bready,
    input  wire [ADDR_W-1:0]   s_axil_araddr,
    input  wire [2:0]          s_axil_arprot,
    input  wire                s_axil_arvalid,
    output wire                s_axil_arready,
    output wire [DATA_W-1:0]   s_axil_rdata,
    output wire [1:0]          s_axil_rresp,
    output wire                s_axil_rvalid,
    input  wire                s_axil_rready,

    output wire [ADDR_W-1:0]   m_axil_awaddr,
    output wire [2:0]          m_axil_awprot,
    output wire                m_axil_awvalid,
    input  wire                m_axil_awready,
    output wire [DATA_W-1:0]   m_axil_wdata,
    output wire [DATA_W/8-1:0] m_axil_wstrb,
    output wire                m_axil_wvalid,
    input  wire                m_axil_wready,
    input  wire [1:0]          m_axil_bresp,
    input  wire                m_axil_bvalid,
    output wire                m_axil_bready,
    output wire [ADDR_W-1:0]   m_axil_araddr,
    output wire [2:0]          m_axil_arprot,
    output wire                m_axil_arvalid,
    input  wire                m_axil_arready,
    input  wire [DATA_W-1:0]   m_axil_rdata,
    input  wire [1:0]          m_axil_rresp,
    input  wire                m_axil_rvalid,
    output wire                m_axil_rready
);

    nexa_axi_skid #(.W(ADDR_W+3), .BYPASS(BYPASS)) u_aw (
        .clk(clk), .rst_n(rst_n),
        .s_valid(s_axil_awvalid), .s_ready(s_axil_awready),
        .s_data({s_axil_awprot, s_axil_awaddr}),
        .m_valid(m_axil_awvalid), .m_ready(m_axil_awready),
        .m_data({m_axil_awprot, m_axil_awaddr}));

    nexa_axi_skid #(.W(DATA_W+DATA_W/8), .BYPASS(BYPASS)) u_w (
        .clk(clk), .rst_n(rst_n),
        .s_valid(s_axil_wvalid), .s_ready(s_axil_wready),
        .s_data({s_axil_wstrb, s_axil_wdata}),
        .m_valid(m_axil_wvalid), .m_ready(m_axil_wready),
        .m_data({m_axil_wstrb, m_axil_wdata}));

    nexa_axi_skid #(.W(2), .BYPASS(BYPASS)) u_b (
        .clk(clk), .rst_n(rst_n),
        .s_valid(m_axil_bvalid), .s_ready(m_axil_bready),
        .s_data(m_axil_bresp),
        .m_valid(s_axil_bvalid), .m_ready(s_axil_bready),
        .m_data(s_axil_bresp));

    nexa_axi_skid #(.W(ADDR_W+3), .BYPASS(BYPASS)) u_ar (
        .clk(clk), .rst_n(rst_n),
        .s_valid(s_axil_arvalid), .s_ready(s_axil_arready),
        .s_data({s_axil_arprot, s_axil_araddr}),
        .m_valid(m_axil_arvalid), .m_ready(m_axil_arready),
        .m_data({m_axil_arprot, m_axil_araddr}));

    nexa_axi_skid #(.W(DATA_W+2), .BYPASS(BYPASS)) u_r (
        .clk(clk), .rst_n(rst_n),
        .s_valid(m_axil_rvalid), .s_ready(m_axil_rready),
        .s_data({m_axil_rresp, m_axil_rdata}),
        .m_valid(s_axil_rvalid), .m_ready(s_axil_rready),
        .m_data({s_axil_rresp, s_axil_rdata}));

endmodule
