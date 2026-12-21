//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_uart_rx.v
//  Module      : nexa_uart_rx
//  Description : UART receiver with 16x oversampling. Synchronises the
//                asynchronous RXD pin, finds the start bit, samples every bit
//                in the middle and reports one received character with its
//                parity / framing / break flags.
//  Clock/Reset : clk / rst_n (async assert, active-low). Single clock domain;
//                RXD is synchronised inside (nexa_cdc_sync).
//  Version     : 1.1
//  Parameters  : SYNC_STAGES  synchroniser depth (>= 2)
//                MAJORITY     1 = each bit is the majority of 3 samples around
//                             its centre (noise filter), 0 = single sample
//  Notes       : - Reset state of the synchroniser is the IDLE line level: the
//                  inverted pin is synchronised, so its reset value 0 means
//                  "line high". There is no false start bit after reset.
//                - The frame format (data bits, parity) is captured at the start
//                  bit: changing the configuration during a frame does not
//                  corrupt it (same as the transmitter).
//                - Start bit is validated at its centre; a shorter glitch is
//                  ignored.
//                - After a framing error (or a break) the receiver waits for
//                  the line to go high again before it looks for a new start
//                  bit, so a long break gives ONE character, not a stream.
//                - valid_o is a 1-cycle pulse; data_o / flags are only valid
//                  while it is high (they are cleared by the next start bit).
//                - The next start bit is accepted as soon as the stop bit has
//                  been sampled (half a bit early), so back-to-back frames
//                  from a slightly faster sender are received.
//                data_o is right aligned: bits above the frame width are 0.
//                brk_o : framing error with every received bit low
//                        (start, data and parity). fe_o is set as well.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_uart_rx #(
    parameter SYNC_STAGES = 2,
    parameter MAJORITY    = 1
) (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        tick16_i,
    input  wire        en_i,

    // frame format
    input  wire [1:0]  data_bits_i,
    input  wire        par_en_i,
    input  wire        par_odd_i,
    input  wire        par_stick_i,

    // line (asynchronous)
    input  wire        rxd_i,

    // received character
    output wire        valid_o,
    output wire [7:0]  data_o,
    output wire        pe_o,
    output wire        fe_o,
    output wire        brk_o,

    output wire        busy_o
);

    localparam [2:0] S_IDLE  = 3'd0,
                     S_START = 3'd1,
                     S_DATA  = 3'd2,
                     S_PAR   = 3'd3,
                     S_STOP  = 3'd4;

    //--------------------------------------------------------------------------
    // Input synchroniser (inverted: reset value = idle line)
    //--------------------------------------------------------------------------
    wire rxd_inv_sync;
    nexa_cdc_sync #(.WIDTH(1), .STAGES(SYNC_STAGES)) u_sync (
        .clk(clk), .rst_n(rst_n), .d_i(~rxd_i), .q_o(rxd_inv_sync)
    );
    wire rxd = ~rxd_inv_sync;

    //--------------------------------------------------------------------------
    // Sample point: single sample or majority of 3
    //--------------------------------------------------------------------------
    reg  [1:0] hist_q;                   // samples at the 2 previous ticks
    wire       maj_ab = hist_q[1] & hist_q[0];
    wire       maj_ac = hist_q[1] & rxd;
    wire       maj_bc = hist_q[0] & rxd;
    wire       maj3   = maj_ab | maj_ac | maj_bc;
    wire       samp   = (MAJORITY != 0) ? maj3 : rxd;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)         hist_q <= 2'b11;
        else if (tick16_i)  hist_q <= {hist_q[0], rxd};
    end

    //--------------------------------------------------------------------------
    // State
    //--------------------------------------------------------------------------
    reg [2:0] state_q;
    reg [3:0] cnt_q;
    reg [2:0] bcnt_q;
    reg [7:0] data_q;
    reg       par_acc_q;                 // xor of the received data bits
    reg       zero_q;                    // every sampled bit so far was 0
    reg       pe_q, fe_q, brk_q;
    reg       valid_q;
    reg       need_idle_q;               // wait for line high after an error

    // frame format, captured at the start bit (like the transmitter)
    reg [1:0] db_q;
    reg       par_en_q, par_odd_q, par_stick_q;

    wire idle      = (state_q == S_IDLE);
    wire start_det = idle & en_i & ~need_idle_q & ~rxd;

    wire [2:0] last_idx = {1'b1, db_q};                  // 4 + db = 4..7
    wire       last_bit = (bcnt_q == last_idx);

    // decision points
    wire dec_start = tick16_i & (state_q == S_START) & (cnt_q == 4'd8);
    wire dec_bit   = tick16_i & (cnt_q == 4'd15) &
                     ((state_q == S_DATA) | (state_q == S_PAR) |
                      (state_q == S_STOP));

    wire [3:0] cnt_inc  = cnt_q + 4'd1;
    wire [2:0] bcnt_inc = bcnt_q + 3'd1;

    // expected parity bit (same rule as the transmitter)
    wire       par_calc = par_acc_q ^ par_odd_q;
    wire       par_exp  = par_stick_q ? par_odd_q : par_calc;
    wire       par_bad  = (samp != par_exp);

    // stop bit result
    wire       stop_bad = ~samp;
    wire       is_break = stop_bad & zero_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_q     <= S_IDLE;
            cnt_q       <= 4'd0;
            bcnt_q      <= 3'd0;
            data_q      <= 8'd0;
            par_acc_q   <= 1'b0;
            zero_q      <= 1'b1;
            pe_q        <= 1'b0;
            fe_q        <= 1'b0;
            brk_q       <= 1'b0;
            valid_q     <= 1'b0;
            need_idle_q <= 1'b0;
            db_q        <= 2'd3;
            par_en_q    <= 1'b0;
            par_odd_q   <= 1'b0;
            par_stick_q <= 1'b0;
        end else begin
            valid_q <= 1'b0;

            if (idle && rxd) need_idle_q <= 1'b0;

            if (!en_i) begin
                state_q <= S_IDLE;
            end else if (start_det) begin
                state_q   <= S_START;
                cnt_q     <= 4'd0;
                bcnt_q    <= 3'd0;
                data_q    <= 8'd0;
                par_acc_q <= 1'b0;
                zero_q    <= 1'b1;
                pe_q      <= 1'b0;
                db_q        <= data_bits_i;
                par_en_q    <= par_en_i;
                par_odd_q   <= par_odd_i;
                par_stick_q <= par_stick_i;
            end else begin
                if (tick16_i && !idle) cnt_q <= cnt_inc;

                // ---- start bit centre ----
                if (dec_start) begin
                    if (samp) begin
                        state_q <= S_IDLE;           // glitch, not a start bit
                    end else begin
                        state_q <= S_DATA;
                        cnt_q   <= 4'd0;
                    end
                end

                // ---- data / parity / stop bit centres ----
                if (dec_bit) begin
                    cnt_q <= 4'd0;
                    case (state_q)
                        S_DATA: begin
                            data_q[bcnt_q] <= samp;
                            par_acc_q      <= par_acc_q ^ samp;
                            if (samp) zero_q <= 1'b0;
                            if (last_bit) begin
                                if (par_en_q) state_q <= S_PAR;
                                else          state_q <= S_STOP;
                            end else begin
                                bcnt_q <= bcnt_inc;
                            end
                        end
                        S_PAR: begin
                            pe_q    <= par_bad;
                            if (samp) zero_q <= 1'b0;
                            state_q <= S_STOP;
                        end
                        S_STOP: begin
                            fe_q    <= stop_bad;
                            brk_q   <= is_break;
                            valid_q <= 1'b1;
                            state_q <= S_IDLE;
                            if (stop_bad) need_idle_q <= 1'b1;
                        end
                        default: state_q <= S_IDLE;
                    endcase
                end
            end
        end
    end

    assign valid_o = valid_q;
    assign data_o  = data_q;
    assign pe_o    = pe_q;
    assign fe_o    = fe_q;
    assign brk_o   = brk_q;
    assign busy_o  = ~idle;

endmodule
