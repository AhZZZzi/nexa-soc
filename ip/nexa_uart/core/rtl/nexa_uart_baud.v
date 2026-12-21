//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_uart_baud.v
//  Module      : nexa_uart_baud
//  Description : Fractional baud-rate generator. Produces a 1-cycle tick at
//                16x the baud rate (tick16_o) and a free-running tick once per
//                bit time (tick_bit_o = tick16 / 16) used for timeouts.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.1
//  Notes       : tick16 period = DIV + FRAC/16 clock cycles
//                baud          = fclk / (16 * (DIV + FRAC/16))
//                Example 100 MHz, 115200 baud: 100e6/(16*115200) = 54.25
//                                              -> DIV = 54, FRAC = 4
//                DIV = 0 stops the generator (no ticks).
//                The fractional part is a 4-bit phase accumulator: every time
//                it overflows, one period is stretched by one clock cycle.
//                A change of DIV / FRAC takes effect at the next tick.
//                Only small counters and short adders: no multiplier/divider.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_uart_baud #(
    parameter DIV_W = 16
) (
    input  wire              clk,
    input  wire              rst_n,

    input  wire              en_i,        // 0 = hold counters, no ticks
    input  wire [DIV_W-1:0]  div_i,       // integer part, 0 = off
    input  wire [3:0]        frac_i,      // fractional part, units of 1/16

    output wire              tick16_o,    // 1 cycle, 16x baud
    output wire              tick_bit_o   // 1 cycle, 1x baud (free running)
);

    reg  [DIV_W-1:0] cnt_q;
    reg  [3:0]       acc_q;
    reg  [3:0]       phase_q;

    wire             div_nz   = (div_i != {DIV_W{1'b0}});
    wire             run      = en_i & div_nz;
    wire             cnt_zero = (cnt_q == {DIV_W{1'b0}});
    wire             tick     = run & cnt_zero;

    // fractional accumulator: carry out stretches the next period by 1 cycle
    wire [4:0]       acc_sum   = {1'b0, acc_q} + {1'b0, frac_i};
    wire             acc_carry = acc_sum[4];

    // reload value = DIV - 1, or DIV when the accumulator overflowed
    // (= DIV - 1 + carry, written as a mux: one decrementer, no second adder)
    wire [DIV_W-1:0] one       = {{(DIV_W-1){1'b0}}, 1'b1};
    wire [DIV_W-1:0] div_m1    = div_i - one;
    wire [DIV_W-1:0] reload    = acc_carry ? div_i : div_m1;
    wire [DIV_W-1:0] cnt_dec   = cnt_q - one;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt_q   <= {DIV_W{1'b0}};
            acc_q   <= 4'd0;
            phase_q <= 4'd0;
        end else if (!run) begin
            cnt_q   <= {DIV_W{1'b0}};
            acc_q   <= 4'd0;
            phase_q <= 4'd0;
        end else if (cnt_zero) begin
            cnt_q   <= reload;
            acc_q   <= acc_sum[3:0];
            phase_q <= phase_q + 4'd1;
        end else begin
            cnt_q   <= cnt_dec;
        end
    end

    assign tick16_o   = tick;
    assign tick_bit_o = tick & (phase_q == 4'd15);

endmodule
