//==============================================================================
//  NEXA-SoC
//------------------------------------------------------------------------------
//  File        : nexa_boot_rom_axil.v
//  Module      : nexa_boot_rom_axil
//  Description : Read-only boot ROM, AXI4-Lite slave, 32-bit data.
//                1-cycle read latency, registered outputs.
//                Writes are rejected with SLVERR.
//  Bus         : AXI4-Lite slave (high-speed bus)
//  Author      : NEXA-SoC Team
//  Revision    : 1.0
//==============================================================================
`timescale 1ns/1ps

module nexa_boot_rom_axil #(
    parameter ADDR_W      = 32,
    parameter DEPTH_WORDS = 1024,                 // 4 KB, must be power of 2
    parameter INIT_FILE   = "boot_rom.hex"
)(
    input  wire              clk,
    input  wire              resetn,

    // Write address channel
    input  wire [ADDR_W-1:0] s_axil_awaddr,
    input  wire              s_axil_awvalid,
    output reg               s_axil_awready,
    // Write data channel
    input  wire [31:0]       s_axil_wdata,
    input  wire [3:0]        s_axil_wstrb,
    input  wire              s_axil_wvalid,
    output reg               s_axil_wready,
    // Write response channel
    output wire [1:0]        s_axil_bresp,
    output reg               s_axil_bvalid,
    input  wire              s_axil_bready,
    // Read address channel
    input  wire [ADDR_W-1:0] s_axil_araddr,
    input  wire              s_axil_arvalid,
    output wire              s_axil_arready,
    // Read data channel
    output wire [31:0]       s_axil_rdata,
    output wire [1:0]        s_axil_rresp,
    output reg               s_axil_rvalid,
    input  wire              s_axil_rready
);

    localparam IDX_W = $clog2(DEPTH_WORDS);

    //--------------------------------------------------------------------------
    // ROM array (inferred as ROM / block RAM with init file)
    //--------------------------------------------------------------------------
    reg [31:0] mem [0:DEPTH_WORDS-1];
    initial $readmemh(INIT_FILE, mem);

    //--------------------------------------------------------------------------
    // Read path
    //--------------------------------------------------------------------------
    reg [31:0] rd_mem;
    reg        rd_err;

    wire ar_fire  = s_axil_arvalid & s_axil_arready;
    wire in_range = (s_axil_araddr[ADDR_W-1:IDX_W+2] == {(ADDR_W-IDX_W-2){1'b0}})
                    ? 1'b1 : 1'b0;
    // NOTE: upper address bits are compared against 0 because the bus decoder
    //       is assumed to pass only the offset inside this slave. If the bus
    //       passes absolute addresses, mask them in nexa_bus_top instead.

    assign s_axil_arready = ~s_axil_rvalid;

    always @(posedge clk) begin
        if (ar_fire)
            rd_mem <= mem[s_axil_araddr[IDX_W+1:2]];   // no reset: allows BRAM
    end

    always @(posedge clk) begin
        if (!resetn) begin
            s_axil_rvalid <= 1'b0;
            rd_err        <= 1'b0;
        end else begin
            if (ar_fire) begin
                s_axil_rvalid <= 1'b1;
                rd_err        <= ~in_range;
            end else if (s_axil_rvalid & s_axil_rready) begin
                s_axil_rvalid <= 1'b0;
            end
        end
    end

    assign s_axil_rdata = rd_err ? 32'd0 : rd_mem;
    assign s_axil_rresp = rd_err ? 2'b10 : 2'b00;      // SLVERR / OKAY

    //--------------------------------------------------------------------------
    // Write path: always reject (read-only)
    //--------------------------------------------------------------------------
    always @(posedge clk) begin
        if (!resetn) begin
            s_axil_awready <= 1'b0;
            s_axil_wready  <= 1'b0;
            s_axil_bvalid  <= 1'b0;
        end else begin
            if (s_axil_awvalid & s_axil_wvalid & ~s_axil_bvalid & ~s_axil_awready) begin
                s_axil_awready <= 1'b1;
                s_axil_wready  <= 1'b1;
            end else begin
                s_axil_awready <= 1'b0;
                s_axil_wready  <= 1'b0;
            end

            if (s_axil_awready & s_axil_wready)
                s_axil_bvalid <= 1'b1;
            else if (s_axil_bvalid & s_axil_bready)
                s_axil_bvalid <= 1'b0;
        end
    end

    assign s_axil_bresp = 2'b10;                       // SLVERR

endmodule
