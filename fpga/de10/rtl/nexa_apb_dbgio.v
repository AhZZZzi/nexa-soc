//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_apb_dbgio.v
//  Module      : nexa_apb_dbgio
//  Description : Board debug I/O on APB: LEDs, switches, 7-segment value and
//                a free-running tick counter.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Notes       : 0x00 LED_OUT  RW [9:0]    0x04 SW_IN  RO [9:0]
//                0x08 HEX_OUT  RW [31:0]   0x0C TICK   RO (counts clk)
//                Write to RO / unknown offset -> PSLVERR.
//------------------------------------------------------------------------------
`timescale 1ns/1ps
module nexa_apb_dbgio (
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

    input  wire [9:0]   sw_i,
    output wire [9:0]   led_o,
    output wire [31:0]  hex_o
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

    localparam [9:0] A_LED = 10'h000, A_SW = 10'h001, A_HEX = 10'h002, A_TICK = 10'h003;

    reg [9:0]  led_q;
    reg [31:0] hex_q;
    reg [31:0] tick_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            led_q  <= 10'd0;
            hex_q  <= 32'd0;
            tick_q <= 32'd0;
        end else begin
            tick_q <= tick_q + 32'd1;
            if (reg_wr && reg_addr[11:2] == A_LED) led_q <= reg_wdata[9:0];
            if (reg_wr && reg_addr[11:2] == A_HEX) begin
                if (reg_wstrb[0]) hex_q[7:0]   <= reg_wdata[7:0];
                if (reg_wstrb[1]) hex_q[15:8]  <= reg_wdata[15:8];
                if (reg_wstrb[2]) hex_q[23:16] <= reg_wdata[23:16];
                if (reg_wstrb[3]) hex_q[31:24] <= reg_wdata[31:24];
            end
        end
    end

    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;
        case (reg_addr[11:2])
            A_LED:  reg_rdata = {22'd0, led_q};
            A_SW:   begin reg_rdata = {22'd0, sw_i}; reg_err = reg_pwrite; end
            A_HEX:  reg_rdata = hex_q;
            A_TICK: begin reg_rdata = tick_q;        reg_err = reg_pwrite; end
            default: reg_err = 1'b1;
        endcase
    end

    assign led_o = led_q;
    assign hex_o = hex_q;

endmodule
