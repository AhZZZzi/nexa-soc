//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_rc_sbus.v
//  Module      : nexa_rc_sbus
//  Description : SBUS decoder: 8E2 byte receiver (100 kbaud) plus frame
//                assembler (0x0F, 22 data bytes, flags, end byte). Only the
//                first DBYTES data bytes are handed to the shared work buffer
//                (the channels the SoC really uses); the rest are skipped.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Interface   : rxs_i   synchronous line, idle = 1 (the parent inverts / syncs)
//                div_i   clocks per bit (>= 4)
//                gap_i   registered flag "line was silent for > 1 ms" from the
//                        shared interval timer
//                tmr_clr_o  a byte arrived: restart the interval timer
//                we_o / byte_o  registered pulse + the byte (valid while we_o = 1)
//                commit_o  frame complete and valid (registered pulse)
//                err_o     frame dropped (parity, stop, header, end byte)
//                flg_o     SBUS flags byte of the frame being received
//                          (use it only when commit_o = 1)
//  Notes       : - One bit-position counter bit_q does the whole byte sequence:
//                  0 idle, 1 start (half bit), 2..9 data (LSB first), 10 parity,
//                  11 stop. Parity is accumulated while the data bits arrive, so
//                  there is no 8-input XOR on the stop-bit path.
//                - After an error the rest of that frame is ignored until the
//                  line is silent for > 1 ms (gap_i): a header byte value that
//                  appears inside the data can never be taken as a frame start.
//                - End byte accepted: low nibble 0x0 or 0x4 (0x00, 0x04, 0x14,
//                  0x24, 0x34).
//                - The receive shift register sh_q is not touched for >= 10 us
//                  after a byte (next data bit), so byte_o stays valid for the
//                  one cycle the parent needs.
//                - Flops: 4 + BAUD_W + 8 + 2 + 2 (receiver) + 5 + 1 + 4 + 3
//                  (framer) = BAUD_W + 29.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_rc_sbus #(
    parameter BAUD_W = 9,                    // width of the bit counter (>= 3)
    parameter DBYTES = 11                    // data bytes passed on (1 .. 22)
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              en_i,
    input  wire              rxs_i,
    input  wire [BAUD_W-1:0] div_i,
    input  wire              gap_i,

    output wire              tmr_clr_o,
    output wire              we_o,
    output wire [7:0]        byte_o,
    output wire              commit_o,
    output wire              err_o,
    output wire [3:0]        flg_o
);

    //==========================================================================
    // byte receiver
    //==========================================================================
    localparam [BAUD_W-1:0] BAUD_ONE = {{(BAUD_W-1){1'b0}}, 1'b1};

    reg [3:0]        bit_q;
    reg [BAUD_W-1:0] cnt_q;
    reg [7:0]        sh_q;
    reg              par_q, bad_q;
    reg              byte_v_q, byte_e_q;

    wire cnt_z = (cnt_q == {BAUD_W{1'b0}});

    // Control state (async reset)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bit_q    <= 4'd0;
            byte_v_q <= 1'b0;
        end else begin
            byte_v_q <= 1'b0;
            if (!en_i) begin
                bit_q <= 4'd0;
            end else if (bit_q == 4'd0) begin
                if (!rxs_i) bit_q <= 4'd1;                 // falling edge = start bit
            end else if (cnt_z) begin
                case (bit_q)
                    4'd1:    bit_q <= (!rxs_i) ? 4'd2 : 4'd0; // start center vs glitch
                    4'd10:   bit_q <= 4'd11;
                    4'd11: begin
                        byte_v_q <= 1'b1;
                        bit_q    <= 4'd0;
                    end
                    default: bit_q <= bit_q + 4'd1;         // 2..9 data bits
                endcase
            end
        end
    end

    // Byte receiver datapath (no async reset: initialized before byte_v_q pulses)
    always @(posedge clk) begin
        if (en_i) begin
            if (bit_q == 4'd0) begin
                if (!rxs_i) begin
                    cnt_q <= {1'b0, div_i[BAUD_W-1:1]};     // wait half a bit
                    par_q <= 1'b0;
                    bad_q <= 1'b0;
                end
            end else if (!cnt_z) begin
                cnt_q <= cnt_q - BAUD_ONE;
            end else begin
                cnt_q <= div_i - BAUD_ONE;                  // one bit period from now on
                case (bit_q)
                    4'd1:  ;
                    4'd10: bad_q <= (rxs_i != par_q);
                    4'd11: byte_e_q <= bad_q | ~rxs_i;
                    default: begin                          // 2..9 data bits, LSB first
                        sh_q  <= {rxs_i, sh_q[7:1]};
                        par_q <= par_q ^ rxs_i;
                    end
                endcase
            end
        end
    end

    assign tmr_clr_o = byte_v_q;
    assign byte_o    = sh_q;

    //==========================================================================
    // frame assembler (pure non-blocking sequential + combinational next-state)
    //==========================================================================
    reg [4:0] fidx_q;
    reg       drop_q;
    reg [3:0] flg_q;
    reg       commit_q, err_q, we_q;

    wire [4:0] cur_idx  = gap_i ? 5'd0 : fidx_q;            // long silence restarts frame
    wire       cur_drop = gap_i ? 1'b0 : drop_q;

    reg [4:0] nxt_idx;
    reg       nxt_drop, ev_we, ev_commit, ev_err, ev_flg;

    always @* begin
        nxt_idx   = cur_idx;
        nxt_drop  = cur_drop;
        ev_we     = 1'b0;
        ev_commit = 1'b0;
        ev_err    = 1'b0;
        ev_flg    = 1'b0;
        if (!cur_drop) begin
            if (byte_e_q) begin                             // parity / stop error
                nxt_drop = 1'b1;
                ev_err   = 1'b1;
            end else if (cur_idx == 5'd0) begin             // header
                if (sh_q == 8'h0F) nxt_idx = 5'd1;
                else begin
                    nxt_drop = 1'b1;
                    ev_err   = 1'b1;
                end
            end else if (cur_idx <= DBYTES[4:0]) begin      // kept data bytes
                ev_we   = 1'b1;
                nxt_idx = cur_idx + 5'd1;
            end else if (cur_idx < 5'd23) begin             // skipped data bytes
                nxt_idx = cur_idx + 5'd1;
            end else if (cur_idx == 5'd23) begin            // flags
                ev_flg  = 1'b1;
                nxt_idx = 5'd24;
            end else begin                                  // end byte
                if (sh_q[3:0] == 4'h0 || sh_q[3:0] == 4'h4) ev_commit = 1'b1;
                else                                        ev_err    = 1'b1;
                nxt_idx = 5'd0;
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fidx_q   <= 5'd0;
            drop_q   <= 1'b0;
            commit_q <= 1'b0;
            err_q    <= 1'b0;
            we_q     <= 1'b0;
        end else begin
            commit_q <= 1'b0;
            err_q    <= 1'b0;
            we_q     <= 1'b0;
            if (!en_i) begin
                fidx_q <= 5'd0;
                drop_q <= 1'b0;
            end else if (byte_v_q) begin
                fidx_q   <= nxt_idx;
                drop_q   <= nxt_drop;
                we_q     <= ev_we;
                commit_q <= ev_commit;
                err_q    <= ev_err;
            end
        end
    end

    // flg_q only sampled downstream when commit_q = 1 (after cur_idx == 23)
    always @(posedge clk) begin
        if (en_i && byte_v_q && ev_flg) flg_q <= sh_q[3:0];
    end

    assign we_o     = we_q;
    assign commit_o = commit_q;
    assign err_o    = err_q;
    assign flg_o    = flg_q;

endmodule
