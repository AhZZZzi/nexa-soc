//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_uart_tx.v
//  Module      : nexa_uart_tx
//  Description : UART transmitter. Takes one byte from a first-word-fall-through
//                source (valid / ready) and shifts it out LSB first:
//                START, 5..8 data bits, optional parity, 1 or 2 STOP bits.
//  Clock/Reset : clk / rst_n (async assert, active-low). Single clock domain;
//                all timing comes from tick16_i (1-cycle pulse, 16x baud).
//  Version     : 1.1
//  Notes       : - A frame starts on a tick16 pulse, so the start bit is exactly
//                  16 ticks long. After the last STOP bit the line stays idle
//                  until the next tick16 (gap of 1/16 bit between frames).
//                - Frame format is captured when the frame starts: changing the
//                  configuration during a frame does not corrupt it.
//                - go_i = 0 (TX disabled or CTS not asserted) only blocks the
//                  START of a new frame. A frame in progress is always finished.
//                - brk_i holds the line low (break condition). txd_o is a flop,
//                  so it is glitch-free and can drive a pad directly.
//                - ready_o is a 1-cycle pulse together with the load: connect it
//                  to rd_ready_i of a FWFT FIFO.
//                data_bits_i : 0 = 5, 1 = 6, 2 = 7, 3 = 8 data bits
//                par_stick_i : parity bit forced to par_odd_i (1 = mark,
//                              0 = space) instead of the computed parity.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_uart_tx (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        tick16_i,

    // frame format
    input  wire [1:0]  data_bits_i,
    input  wire        stop2_i,
    input  wire        par_en_i,
    input  wire        par_odd_i,
    input  wire        par_stick_i,

    // control
    input  wire        go_i,
    input  wire        brk_i,

    // data source (FWFT)
    input  wire        valid_i,
    input  wire [7:0]  data_i,
    output wire        ready_o,

    // line and status
    output wire        txd_o,
    output wire        busy_o,
    output wire        done_o            // 1 cycle at the end of every frame
);

    localparam [2:0] S_IDLE  = 3'd0,
                     S_START = 3'd1,
                     S_DATA  = 3'd2,
                     S_PAR   = 3'd3,
                     S_STOP  = 3'd4;

    reg [2:0] state_q;
    reg [3:0] tcnt_q;          // tick16 inside one bit
    reg [2:0] bcnt_q;          // data bit index
    reg [7:0] shreg_q;
    reg       par_bit_q;
    reg       stop_2nd_q;      // second stop bit is running
    reg       txd_q;           // line value before the break override
    reg       txd_out_q;

    // format captured at the start of a frame
    reg [1:0] db_q;
    reg       stop2_q;
    reg       par_en_q;

    //--------------------------------------------------------------------------
    // Frame start
    //--------------------------------------------------------------------------
    wire idle      = (state_q == S_IDLE);
    wire start_now = idle & valid_i & go_i & tick16_i;

    assign ready_o = start_now;

    //--------------------------------------------------------------------------
    // Parity of the byte to send (only the data bits that are really sent)
    //--------------------------------------------------------------------------
    reg [7:0] par_mask;
    always @* begin
        case (data_bits_i)
            2'd0:    par_mask = 8'h1F;
            2'd1:    par_mask = 8'h3F;
            2'd2:    par_mask = 8'h7F;
            default: par_mask = 8'hFF;
        endcase
    end

    wire [7:0] par_data   = data_i & par_mask;
    wire       par_xor    = ^par_data;
    wire       par_calc   = par_xor ^ par_odd_i;
    wire       par_choice = par_stick_i ? par_odd_i : par_calc;

    //--------------------------------------------------------------------------
    // Bit timing
    //--------------------------------------------------------------------------
    wire bit_end   = tick16_i & (tcnt_q == 4'd15);
    wire [2:0] last_idx = {1'b1, db_q};                  // 4 + db = 4..7
    wire last_data = (bcnt_q == last_idx);

    wire [7:0] shreg_shift = {1'b0, shreg_q[7:1]};
    wire [3:0] tcnt_inc    = tcnt_q + 4'd1;
    wire [2:0] bcnt_inc    = bcnt_q + 3'd1;

    //--------------------------------------------------------------------------
    // FSM
    //--------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_q    <= S_IDLE;
            tcnt_q     <= 4'd0;
            bcnt_q     <= 3'd0;
            shreg_q    <= 8'd0;
            par_bit_q  <= 1'b0;
            stop_2nd_q <= 1'b0;
            txd_q      <= 1'b1;
            db_q       <= 2'd3;
            stop2_q    <= 1'b0;
            par_en_q   <= 1'b0;
        end else begin
            if (start_now) begin
                state_q    <= S_START;
                tcnt_q     <= 4'd0;
                bcnt_q     <= 3'd0;
                shreg_q    <= data_i;
                par_bit_q  <= par_choice;
                stop_2nd_q <= 1'b0;
                txd_q      <= 1'b0;
                db_q       <= data_bits_i;
                stop2_q    <= stop2_i;
                par_en_q   <= par_en_i;
            end else if (!idle) begin
                if (tick16_i) tcnt_q <= tcnt_inc;       // wraps 15 -> 0

                if (bit_end) begin
                    case (state_q)
                        S_START: begin
                            state_q <= S_DATA;
                            bcnt_q  <= 3'd0;
                            txd_q   <= shreg_q[0];
                            shreg_q <= shreg_shift;
                        end
                        S_DATA: begin
                            if (last_data) begin
                                if (par_en_q) begin
                                    state_q <= S_PAR;
                                    txd_q   <= par_bit_q;
                                end else begin
                                    state_q <= S_STOP;
                                    txd_q   <= 1'b1;
                                end
                            end else begin
                                bcnt_q  <= bcnt_inc;
                                txd_q   <= shreg_q[0];
                                shreg_q <= shreg_shift;
                            end
                        end
                        S_PAR: begin
                            state_q <= S_STOP;
                            txd_q   <= 1'b1;
                        end
                        S_STOP: begin
                            if (stop2_q && !stop_2nd_q) begin
                                stop_2nd_q <= 1'b1;
                            end else begin
                                state_q    <= S_IDLE;
                                stop_2nd_q <= 1'b0;
                            end
                        end
                        default: state_q <= S_IDLE;
                    endcase
                end
            end
        end
    end

    //--------------------------------------------------------------------------
    // Output flop (break override), status
    //--------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) txd_out_q <= 1'b1;
        else        txd_out_q <= txd_q & ~brk_i;
    end

    wire frame_end = bit_end & (state_q == S_STOP) &
                     (~stop2_q | stop_2nd_q);

    assign txd_o  = txd_out_q;
    assign busy_o = ~idle;
    assign done_o = frame_end;

endmodule
