// Formal wrapper: nexa_uart_baud, exhaustive over every DIV / FRAC (DIV_W = 2).
// Proves: the gap between ticks is DIV or DIV+1; ANY 16 consecutive gaps add up
// to exactly 16*DIV + FRAC; tick_bit is the 16th tick; no tick with DIV = 0.
`timescale 1ns/1ps
module f_baud (
    input wire       clk,
    input wire       rst_n,
    input wire       en_i,
    input wire [1:0] div_i,
    input wire [3:0] frac_i
);
    wire t16, tb;
    nexa_uart_baud #(.DIV_W(2)) dut (.clk(clk), .rst_n(rst_n), .en_i(en_i),
        .div_i(div_i), .frac_i(frac_i), .tick16_o(t16), .tick_bit_o(tb));

    // reset in the first cycle only; inputs constant afterwards
    reg first = 1'b1;
    always @(posedge clk) first <= 1'b0;
    always @* assume (rst_n == !first);

    reg [1:0] div_q; reg [3:0] frac_q; reg en_q;
    always @(posedge clk) begin div_q <= div_i; frac_q <= frac_i; en_q <= en_i; end
    always @(posedge clk) if (!first) begin
        assume (div_i == div_q); assume (frac_i == frac_q); assume (en_i == en_q);
    end

    wire running = en_i && (div_i != 2'd0);

    // gap measurement: age = cycles since the previous tick
    wire [3:0] start_ph = $anyconst;           // the window of 16 gaps starts here
    always @* assume (start_ph <= 4'd14);

    reg [7:0] age;
    reg       seen;
    reg [3:0] tc;                              // ticks since reset, mod 16
    reg [5:0] tn;                              // ticks since reset
    reg [9:0] sum;                             // gaps accumulated in the window
    wire [5:0] w_lo = {2'd0, start_ph} + 6'd1;     // first gap of the window ends at tick w_lo
    wire [5:0] w_hi = {2'd0, start_ph} + 6'd16;    // last gap ends at tick w_hi
    wire [9:0] expect_sum = {4'd0, div_i, 4'd0} + {6'd0, frac_i};   // 16*DIV + FRAC

    always @(posedge clk) begin
        if (first) begin
            age <= 8'd0; seen <= 1'b0; tc <= 4'd0; tn <= 6'd0; sum <= 10'd0;
        end else if (t16) begin
            age  <= 8'd1;
            seen <= 1'b1;
            tc   <= tc + 4'd1;
            if (tn != 6'd63) tn <= tn + 6'd1;          // saturate: never wraps into the window again
            if (seen && tn >= w_lo && tn < w_hi) sum <= sum + {2'd0, age};
        end else begin
            age <= age + 8'd1;
        end
    end

    always @(posedge clk) if (!first) begin
        if (!running) assert (!t16);                                   // stopped: no tick
        if (running && t16 && seen)                                    // gap is DIV or DIV+1
            assert (age == {6'd0, div_i} || age == {6'd0, div_i} + 8'd1);
        if (running) assert (tb == (t16 && tc == 4'd15));              // 1x tick = every 16th
        if (running && t16 && seen && tn == w_hi)                      // 16 gaps = 16*DIV+FRAC
            assert (sum + {2'd0, age} == expect_sum);
    end

    // the properties above must be reachable, not vacuous
    always @(posedge clk) if (!first && running) begin
        cover (t16 && tn == 6'd20);
        cover (tb);
        cover (t16 && tn == w_hi && seen);
    end
endmodule
