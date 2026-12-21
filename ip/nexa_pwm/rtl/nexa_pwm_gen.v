//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_pwm_gen.v
//  Module      : nexa_pwm_gen
//  Description : Classic servo / ESC PWM for N_CH channels with one shared
//                period timer (PWM 50..500 Hz, OneShot125, OneShot42,
//                Multishot: only the three timing values change).
//                  width = MIN + (cmd * (MAX - MIN)) >> 11      cmd = 0..2047
//                width, period, MIN, MAX and SAFE are in clock cycles.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Notes       : - The widths are computed in the background by ONE shared
//                  sequential multiplier (nexa_seq_mul), channel after channel,
//                  and copied to the active registers at the start of every
//                  period, so a pulse never changes while it is being drawn.
//                - safe_i = 1: the pulse width is safe_w_i for every channel
//                  (normally the "minimum throttle" pulse; an ESC without any
//                  signal may beep, a ESC with a minimum pulse stays quiet).
//                - The first pulse after enable appears in the second period.
//                - While en_i = 0 the lines stay low.
//                - Outputs are registers (glitch-free).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_pwm_gen #(
    parameter N_CH = 4
) (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 en_i,
    input  wire                 safe_i,

    input  wire [19:0]          period_i,
    input  wire [19:0]          min_i,
    input  wire [19:0]          max_i,
    input  wire [19:0]          safe_w_i,

    input  wire [N_CH*11-1:0]   cmd_i,
    output reg  [N_CH-1:0]      out_o
);

    localparam CH_W = (N_CH > 1) ? $clog2(N_CH) : 1;

    //--------------------------------------------------------------------------
    // background width computation
    //--------------------------------------------------------------------------
    reg  [CH_W-1:0] c_q;
    reg             go_q, wait_q;
    reg  [19:0]     wnext_q [0:N_CH-1];
    reg  [19:0]     wcur_q  [0:N_CH-1];

    wire [19:0]     range  = (max_i > min_i) ? (max_i - min_i) : 20'd0;
    wire            mul_done;
    wire [31:0]     mul_p;

    nexa_seq_mul #(.A_W(12), .B_W(20)) u_mul (
        .clk(clk), .rst_n(rst_n),
        .start_i(go_q), .a_i({1'b0, cmd_i[c_q*11 +: 11]}), .b_i(range),
        .busy_o(), .done_o(mul_done), .p_o(mul_p)
    );

    integer i_mul, i_per;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            c_q    <= {CH_W{1'b0}};
            go_q   <= 1'b0;
            wait_q <= 1'b0;
            for (i_mul = 0; i_mul < N_CH; i_mul = i_mul + 1) wnext_q[i_mul] <= 20'd0;
        end else begin
            go_q <= 1'b0;
            if (!wait_q) begin
                go_q   <= 1'b1;
                wait_q <= 1'b1;
            end else if (mul_done) begin
                wnext_q[c_q] <= safe_i ? safe_w_i : (min_i + mul_p[30:11]);
                wait_q       <= 1'b0;
                c_q          <= (c_q == N_CH - 1) ? {CH_W{1'b0}} : (c_q + {{(CH_W-1){1'b0}}, 1'b1});
            end
        end
    end

    //--------------------------------------------------------------------------
    // period counter and pulse generation
    //--------------------------------------------------------------------------
    reg [19:0] pcnt_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pcnt_q <= 20'd0;
            out_o  <= {N_CH{1'b0}};
            for (i_per = 0; i_per < N_CH; i_per = i_per + 1) wcur_q[i_per] <= 20'd0;
        end else begin
            if (!en_i) begin
                pcnt_q <= 20'd0;
                out_o  <= {N_CH{1'b0}};
                for (i_per = 0; i_per < N_CH; i_per = i_per + 1) wcur_q[i_per] <= 20'd0;
            end else begin
                if (pcnt_q >= period_i - 20'd1) begin
                    pcnt_q <= 20'd0;
                    for (i_per = 0; i_per < N_CH; i_per = i_per + 1) wcur_q[i_per] <= wnext_q[i_per];
                end else begin
                    pcnt_q <= pcnt_q + 20'd1;
                end
                for (i_per = 0; i_per < N_CH; i_per = i_per + 1) out_o[i_per] <= (pcnt_q < wcur_q[i_per]);
            end
        end
    end

endmodule