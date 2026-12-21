// Formal wrapper: nexa_uart_rx with FREE inputs (any line pattern, any tick
// pattern, configuration changing on any cycle).
// Proves safety properties of the character interface:
//   * valid_o never two cycles in a row
//   * data_o has no bits above the frame width that was captured at the start bit
//   * no parity error reported when parity was off for that frame
//   * a break (brk_o) always comes with a framing error and all-zero data
//   * disabling the receiver (en_i low) stops it on the next cycle
`timescale 1ns/1ps
module f_rx (
    input wire       clk,
    input wire       rst_n,
    input wire       tick16_i,
    input wire       en_i,
    input wire [1:0] db,
    input wire       par_en,
    input wire       par_odd,
    input wire       par_stick,
    input wire       rxd_i
);
`ifdef NOMAJ
    localparam MAJ = 0;
`else
    localparam MAJ = 1;
`endif
    wire       valid, pe, fe, brk, busy;
    wire [7:0] data;
    nexa_uart_rx #(.SYNC_STAGES(2), .MAJORITY(MAJ)) dut (.clk(clk), .rst_n(rst_n),
        .tick16_i(tick16_i), .en_i(en_i), .data_bits_i(db), .par_en_i(par_en),
        .par_odd_i(par_odd), .par_stick_i(par_stick), .rxd_i(rxd_i),
        .valid_o(valid), .data_o(data), .pe_o(pe), .fe_o(fe), .brk_o(brk), .busy_o(busy));

    reg first = 1'b1;
    always @(posedge clk) first <= 1'b0;
    always @* assume (rst_n == !first);

    function [7:0] fmask; input [1:0] d;
        case (d) 2'd0: fmask = 8'h1F; 2'd1: fmask = 8'h3F; 2'd2: fmask = 8'h7F; default: fmask = 8'hFF; endcase
    endfunction

    // format the DUT captured when the frame started = inputs of the cycle before busy rose
    reg        busy_q, valid_q, en_q;
    reg [1:0]  db_p;  reg par_en_p;          // inputs of the previous cycle
    reg [1:0]  db_c;  reg par_en_c;          // captured for the running frame
    always @(posedge clk) begin
        busy_q <= busy; valid_q <= valid; en_q <= en_i; db_p <= db; par_en_p <= par_en;
        if (busy && !busy_q) begin db_c <= db_p; par_en_c <= par_en_p; end
    end

    always @(posedge clk) if (!first) begin
        if (valid_q) assert (!valid);
        if (valid)   assert ((data & ~fmask(db_c)) == 8'd0);
        if (valid && !par_en_c) assert (!pe);
        if (valid && brk) assert (fe && data == 8'd0);
        if (!en_q) assert (!busy);
    end

    always @(posedge clk) if (!first) begin
        cover (valid);
        cover (valid && brk);
        cover (valid && pe);
        cover (valid && fe && !brk);
        cover (valid && !fe && !pe && db_c == 2'd3 && par_en_c);
    end
endmodule
