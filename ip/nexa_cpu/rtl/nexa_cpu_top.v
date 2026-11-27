//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_cpu_top.v
//  Module      : nexa_cpu_top
//  Description : PicoRV32 (RV32IMC) wrapper. AXI4-Lite master converted to
//                the AXI4 master port used by nexa_axi_xbar (master 0).
//  Clock/Reset : clk / rst_n (reset must be synchronised outside; PicoRV32
//                samples resetn synchronously)
//  Version     : 1.1
//  Notes       : - Core: third_party/picorv32/picorv32.v (ISC licence),
//                  module picorv32_axi. Never edit the upstream file.
//                - Reset PC = Boot ROM base. IRQ vector = ROM base + 0x10.
//                - AXI tie-offs: ID=0, LEN=0, SIZE=3'b010, BURST=INCR,
//                  WLAST=1. The core is a single-beat master.
//                - The core has no BRESP/RRESP input: bus errors are not
//                  seen by software. bus_err_o pulses for one cycle when the
//                  bus answers SLVERR/DECERR (hook it to an IRQ or status).
//                - IRQ is PicoRV32's own scheme (custom instructions), not
//                  the RISC-V privileged CSR/PLIC model.
//------------------------------------------------------------------------------
`timescale 1ns/1ps
`include "nexa_addr_map.vh"

module nexa_cpu_top #(
    parameter ID_W           = 4,
    parameter [0:0] COMPRESSED_ISA = 1,
    parameter [0:0] ENABLE_MUL     = 1,
    parameter [0:0] ENABLE_DIV     = 1,
    parameter [0:0] BARREL_SHIFTER = 1,
    parameter [0:0] ENABLE_IRQ     = 1,
    parameter [31:0] PROGADDR_RESET = `NEXA_BOOTROM_BASE,
    parameter [31:0] PROGADDR_IRQ   = `NEXA_BOOTROM_BASE + 32'h0000_0010,
    parameter [31:0] STACKADDR      = `NEXA_SRAM_BASE + `NEXA_SRAM_BYTES
) (
    input  wire                 clk,
    input  wire                 rst_n,

    // ---------------- AXI4 master (to xbar master 0) ----------------
    output wire [ID_W-1:0]      m_awid,
    output wire [31:0]          m_awaddr,
    output wire [7:0]           m_awlen,
    output wire [2:0]           m_awsize,
    output wire [1:0]           m_awburst,
    output wire                 m_awvalid,
    input  wire                 m_awready,

    output wire [31:0]          m_wdata,
    output wire [3:0]           m_wstrb,
    output wire                 m_wlast,
    output wire                 m_wvalid,
    input  wire                 m_wready,

    input  wire [ID_W-1:0]      m_bid,
    input  wire [1:0]           m_bresp,
    input  wire                 m_bvalid,
    output wire                 m_bready,

    output wire [ID_W-1:0]      m_arid,
    output wire [31:0]          m_araddr,
    output wire [7:0]           m_arlen,
    output wire [2:0]           m_arsize,
    output wire [1:0]           m_arburst,
    output wire                 m_arvalid,
    input  wire                 m_arready,

    input  wire [ID_W-1:0]      m_rid,
    input  wire [31:0]          m_rdata,
    input  wire [1:0]           m_rresp,
    input  wire                 m_rlast,
    input  wire                 m_rvalid,
    output wire                 m_rready,

    // ---------------- interrupts / status ----------------
    input  wire [31:0]          irq_i,
    output wire [31:0]          eoi_o,
    output wire                 trap_o,
    output wire                 bus_err_o
);

    wire [2:0] awprot_unused, arprot_unused;

    picorv32_axi #(
        .ENABLE_COUNTERS     (1),
        .ENABLE_COUNTERS64   (1),
        .ENABLE_REGS_16_31   (1),
        .ENABLE_REGS_DUALPORT(1),
        .TWO_STAGE_SHIFT     (1),
        .BARREL_SHIFTER      (BARREL_SHIFTER),
        .TWO_CYCLE_COMPARE   (0),
        .TWO_CYCLE_ALU       (0),
        .COMPRESSED_ISA      (COMPRESSED_ISA),
        .CATCH_MISALIGN      (1),
        .CATCH_ILLINSN       (1),
        .ENABLE_PCPI         (0),
        .ENABLE_MUL          (ENABLE_MUL),
        .ENABLE_FAST_MUL     (0),
        .ENABLE_DIV          (ENABLE_DIV),
        .ENABLE_IRQ          (ENABLE_IRQ),
        .ENABLE_IRQ_QREGS    (1),
        .ENABLE_IRQ_TIMER    (1),
        .ENABLE_TRACE        (0),
        .REGS_INIT_ZERO      (0),
        .MASKED_IRQ          (32'h0000_0000),
        .LATCHED_IRQ         (32'hFFFF_FFFF),
        .PROGADDR_RESET      (PROGADDR_RESET),
        .PROGADDR_IRQ        (PROGADDR_IRQ),
        .STACKADDR           (STACKADDR)
    ) u_core (
        .clk            (clk),
        .resetn         (rst_n),
        .trap           (trap_o),

        .mem_axi_awvalid(m_awvalid),
        .mem_axi_awready(m_awready),
        .mem_axi_awaddr (m_awaddr),
        .mem_axi_awprot (awprot_unused),
        .mem_axi_wvalid (m_wvalid),
        .mem_axi_wready (m_wready),
        .mem_axi_wdata  (m_wdata),
        .mem_axi_wstrb  (m_wstrb),
        .mem_axi_bvalid (m_bvalid),
        .mem_axi_bready (m_bready),
        .mem_axi_arvalid(m_arvalid),
        .mem_axi_arready(m_arready),
        .mem_axi_araddr (m_araddr),
        .mem_axi_arprot (arprot_unused),
        .mem_axi_rvalid (m_rvalid),
        .mem_axi_rready (m_rready),
        .mem_axi_rdata  (m_rdata),

        .pcpi_valid     (),
        .pcpi_insn      (),
        .pcpi_rs1       (),
        .pcpi_rs2       (),
        .pcpi_wr        (1'b0),
        .pcpi_rd        (32'd0),
        .pcpi_wait      (1'b0),
        .pcpi_ready     (1'b0),

        .irq            (irq_i),
        .eoi            (eoi_o),

        .trace_valid    (),
        .trace_data     ()
    );

    assign m_awid    = {ID_W{1'b0}};
    assign m_awlen   = 8'd0;
    assign m_awsize  = 3'b010;
    assign m_awburst = 2'b01;
    assign m_wlast   = 1'b1;
    assign m_arid    = {ID_W{1'b0}};
    assign m_arlen   = 8'd0;
    assign m_arsize  = 3'b010;
    assign m_arburst = 2'b01;

    reg bus_err_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) bus_err_q <= 1'b0;
        else        bus_err_q <= (m_bvalid & m_bready & m_bresp[1]) |
                                 (m_rvalid & m_rready & m_rresp[1]);
    end
    assign bus_err_o = bus_err_q;

endmodule
