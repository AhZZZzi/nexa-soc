//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_apb_sysctrl.v
//  Module      : nexa_apb_sysctrl
//  Description : System control block at APB slot 0: chip ID, version,
//                scratch register and boot-mode status.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Notes       : Reference template for every new APB peripheral:
//                regif + one register decode block + register flops.
//                0x00 CHIP_ID RO | 0x04 VERSION RO | 0x08 SCRATCH RW
//                0x0C BOOT_MODE RO ([1:0] = boot pins)
//------------------------------------------------------------------------------
`timescale 1ns/1ps
module nexa_apb_sysctrl #(
    parameter [31:0] CHIP_ID = 32'h4E45_5841,   // "NEXA"
    parameter [31:0] VERSION = 32'h0001_0000
) (
    input  wire         clk,
    input  wire         rst_n,

    input  wire         psel,
    input  wire         penable,
    input  wire         pwrite,
    input  wire [11:0]  paddr,
    input  wire [31:0]  pwdata,
    input  wire [3:0]   pstrb,
    output wire [31:0]  prdata,
    output wire         pready,
    output wire         pslverr,

    input  wire [1:0]   boot_mode_i
);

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

    localparam [9:0] A_CHIP_ID   = 10'h000,
                     A_VERSION   = 10'h001,
                     A_SCRATCH   = 10'h002,
                     A_BOOT_MODE = 10'h003;

    reg [31:0] scratch_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            scratch_q <= 32'd0;
        end else if (reg_wr && reg_addr[11:2] == A_SCRATCH) begin
            if (reg_wstrb[0]) scratch_q[7:0]   <= reg_wdata[7:0];
            if (reg_wstrb[1]) scratch_q[15:8]  <= reg_wdata[15:8];
            if (reg_wstrb[2]) scratch_q[23:16] <= reg_wdata[23:16];
            if (reg_wstrb[3]) scratch_q[31:24] <= reg_wdata[31:24];
        end
    end

    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;
        case (reg_addr[11:2])
            A_CHIP_ID:   begin reg_rdata = CHIP_ID;              reg_err = reg_pwrite; end
            A_VERSION:   begin reg_rdata = VERSION;              reg_err = reg_pwrite; end
            A_SCRATCH:   begin reg_rdata = scratch_q;                                  end
            A_BOOT_MODE: begin reg_rdata = {30'd0, boot_mode_i}; reg_err = reg_pwrite; end
            default:     begin reg_rdata = 32'd0;                reg_err = 1'b1;       end
        endcase
    end

endmodule
