//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_boot_rom.v
//  Module      : nexa_boot_rom
//  Description : Boot ROM of the SoC. AXI4 slave (same ports as nexa_axi_sram),
//                read-only, INCR bursts, 1 beat per clock inside a burst.
//                  - writes are consumed and answered SLVERR, nothing is stored
//                  - any beat inside the decoded window but beyond the physical
//                    ROM is answered SLVERR (read data 0), beat by beat
//                    (a stray fetch or pointer no longer aliases into the image)
//                The memory core is nexa_axi_sram (READ_ONLY=1, CHECK_RANGE=1);
//                this wrapper fixes those settings so every user of the Boot
//                ROM gets the same, tested behaviour.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 2.0
//  Parameters  : ROM_ADDR_BITS  words = 2**ROM_ADDR_BITS (12 -> 16 KB at 32 bit)
//                WINDOW_BITS    log2 of the decoded window in bytes (16 -> 64 KB)
//                INIT_FILE      $readmemh image (FPGA / simulation). For an ASIC
//                               the array is replaced by a ROM macro inside
//                               nexa_mem_1rw; this wrapper does not change.
//  Notes       : The previous AXI4-Lite implementation is kept as
//                nexa_boot_rom_axil (ip/nexa_boot_rom/rtl/nexa_boot_rom_axil.v).
//------------------------------------------------------------------------------
`timescale 1ns/1ps
module nexa_boot_rom #(
    parameter ADDR_W        = 32,
    parameter DATA_W        = 32,
    parameter ID_W          = 4,
    parameter ROM_ADDR_BITS = 12,
    parameter WINDOW_BITS   = 16,
    parameter INIT_FILE     = ""
) (
    input  wire                  clk,
    input  wire                  rst_n,

    input  wire [ID_W-1:0]       s_awid,
    input  wire [ADDR_W-1:0]     s_awaddr,
    input  wire [7:0]            s_awlen,
    input  wire [2:0]            s_awsize,
    input  wire                  s_awvalid,
    output wire                  s_awready,

    input  wire [DATA_W-1:0]     s_wdata,
    input  wire [DATA_W/8-1:0]   s_wstrb,
    input  wire                  s_wlast,
    input  wire                  s_wvalid,
    output wire                  s_wready,

    output wire [ID_W-1:0]       s_bid,
    output wire [1:0]            s_bresp,
    output wire                  s_bvalid,
    input  wire                  s_bready,

    input  wire [ID_W-1:0]       s_arid,
    input  wire [ADDR_W-1:0]     s_araddr,
    input  wire [7:0]            s_arlen,
    input  wire [2:0]            s_arsize,
    input  wire                  s_arvalid,
    output wire                  s_arready,

    output wire [ID_W-1:0]       s_rid,
    output wire [DATA_W-1:0]     s_rdata,
    output wire [1:0]            s_rresp,
    output wire                  s_rlast,
    output wire                  s_rvalid,
    input  wire                  s_rready
);

    nexa_axi_sram #(
        .ADDR_W     (ADDR_W),
        .DATA_W     (DATA_W),
        .ID_W       (ID_W),
        .ADDR_BITS  (ROM_ADDR_BITS),
        .READ_ONLY  (1),
        .INIT_FILE  (INIT_FILE),
        .CHECK_RANGE(1),
        .WINDOW_BITS(WINDOW_BITS)
    ) u_rom (
        .clk(clk), .rst_n(rst_n),

        .s_awid(s_awid), .s_awaddr(s_awaddr), .s_awlen(s_awlen), .s_awsize(s_awsize),
        .s_awvalid(s_awvalid), .s_awready(s_awready),
        .s_wdata(s_wdata), .s_wstrb(s_wstrb), .s_wlast(s_wlast),
        .s_wvalid(s_wvalid), .s_wready(s_wready),
        .s_bid(s_bid), .s_bresp(s_bresp), .s_bvalid(s_bvalid), .s_bready(s_bready),

        .s_arid(s_arid), .s_araddr(s_araddr), .s_arlen(s_arlen), .s_arsize(s_arsize),
        .s_arvalid(s_arvalid), .s_arready(s_arready),
        .s_rid(s_rid), .s_rdata(s_rdata), .s_rresp(s_rresp), .s_rlast(s_rlast),
        .s_rvalid(s_rvalid), .s_rready(s_rready)
    );

endmodule
