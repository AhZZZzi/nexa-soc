// Formal wrapper: nexa_uart_tx against a reference model, with FREE inputs:
// tick16 may come on any cycle pattern, the frame format / data / go / break
// change on any cycle (the DUT must latch what it needs when the frame starts).
// Proves: frame length = 16*(start+data+parity+stop) ticks; the line value at
// the middle of every bit is the right bit (start 0, data LSB first, parity,
// stops 1); busy == model; done once per frame; idle line high; break forces low.
`timescale 1ns/1ps
module f_tx (
    input wire       clk,
    input wire       rst_n,
    input wire       tick16_i,
    input wire [1:0] db,
    input wire       stop2,
    input wire       par_en,
    input wire       par_odd,
    input wire       par_stick,
    input wire       go_i,
    input wire       brk_i,
    input wire       valid_i,
    input wire [7:0] data_i
);
    wire ready, txd, busy, done;
    nexa_uart_tx dut (.clk(clk), .rst_n(rst_n), .tick16_i(tick16_i),
        .data_bits_i(db), .stop2_i(stop2), .par_en_i(par_en), .par_odd_i(par_odd),
        .par_stick_i(par_stick), .go_i(go_i), .brk_i(brk_i), .valid_i(valid_i),
        .data_i(data_i), .ready_o(ready), .txd_o(txd), .busy_o(busy), .done_o(done));

    reg first = 1'b1;
    always @(posedge clk) first <= 1'b0;
    always @* assume (rst_n == !first);

    // FWFT source behaviour: valid and data are held until the byte is taken
    reg v_q, r_q; reg [7:0] d_q;
    always @(posedge clk) begin v_q <= valid_i; r_q <= ready; d_q <= data_i; end
    always @(posedge clk) if (!first && v_q && !r_q) begin
        assume (valid_i); assume (data_i == d_q);
    end

    function [7:0] fmask; input [1:0] d;
        case (d) 2'd0: fmask = 8'h1F; 2'd1: fmask = 8'h3F; 2'd2: fmask = 8'h7F; default: fmask = 8'hFF; endcase
    endfunction

    // reference model
    reg        active, brk_seen, brk_q;
    reg [7:0]  dcap;
    reg [1:0]  dbc;
    reg        s2c, penc, poddc, pstc;
    reg [9:0]  tk;                             // ticks strictly before this cycle, since the start tick
    always @(posedge clk) begin
        brk_q <= first ? 1'b0 : brk_i;             // reset wins over break
        if (first) begin active <= 1'b0; brk_seen <= 1'b0; tk <= 10'd0; end
        else if (ready) begin
            active <= 1'b1; dcap <= data_i; dbc <= db; s2c <= stop2; penc <= par_en;
            poddc <= par_odd; pstc <= par_stick; tk <= 10'd0; brk_seen <= brk_i;
        end else if (active) begin
            if (tick16_i) tk <= tk + 10'd1;
            if (brk_i) brk_seen <= 1'b1;
            if (done) active <= 1'b0;
        end
    end

    wire [9:0] nbits      = 10'd5 + {8'd0, dbc};
    wire [9:0] frame_bits = 10'd1 + nbits + {9'd0, penc} + (s2c ? 10'd2 : 10'd1);
    wire [5:0] idx        = tk[9:4];
    wire       mid        = (tk[3:0] == 4'd8);
    wire       par_val    = pstc ? poddc : ((^(dcap & fmask(dbc))) ^ poddc);
    reg        exp_bit;
    always @* begin
        if (idx == 6'd0)                              exp_bit = 1'b0;               // start
        else if ({4'd0, idx} <= nbits)                exp_bit = dcap[idx - 6'd1];   // data
        else if (penc && {4'd0, idx} == nbits + 10'd1) exp_bit = par_val;           // parity
        else                                          exp_bit = 1'b1;               // stop
    end

    always @(posedge clk) if (!first) begin
        assert (busy == active);
        if (done) begin
            assert (active);
            assert (tk == (frame_bits << 4) - 10'd1);
        end
        if (active && tick16_i && mid && !brk_seen && !brk_i) assert (txd == exp_bit);
        if (ready) assert (!active && valid_i && go_i && tick16_i);
        if (!active && valid_i && go_i && tick16_i) assert (ready);
        if (brk_q) assert (!txd);
        if (!active && !brk_q) assert (txd);
    end

    always @(posedge clk) if (!first) begin
        cover (done);
        cover (done && penc && s2c && dbc == 2'd3);
        cover (done && !penc && !s2c && dbc == 2'd0);
        cover (active && brk_seen);
    end
endmodule
