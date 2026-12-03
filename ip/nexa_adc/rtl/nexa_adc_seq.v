//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_adc_seq.v
//  Module      : nexa_adc_seq
//  Description : Channel sequencer. On a trigger it converts every enabled
//                channel once, in ascending order (one "sweep"). In continuous
//                mode the sweep restarts by itself until cont_i is cleared.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.4
//  Notes       : - Plain level handshake with nexa_adc_sar: start_o is held
//                  until busy_i rises, then we wait for done_i.
//                - No result registers here: the SAR already holds data_i while
//                  done_i is high, so res_* are simply that cycle's view
//                  (res_vld_o = done in S_WAIT, res_ch_o = cur_q).
//                - Next / first enabled channel = small priority networks over
//                  NUM_CH (<= 8) bits; no arithmetic.
//                - Oversampling support: with ovs_i = n each enabled channel is
//                  converted N = 2^n times in a row before moving on (n <= OVS_MAX
//                  is enforced by the parent). res_first_o / res_last_o flag the
//                  first / last conversion of that group; averaging itself lives
//                  in nexa_adc_avg, this block only counts.
//                - en_i = 0 aborts the sweep (no EOS pulse).
//                - accept_o : 1-clk pulse when a trigger is consumed.
//                - res_vld_o: 1-clk pulse, res_ch_o / res_data_o valid with it.
//                - eos_o    : 1-clk pulse, one clock AFTER the last result of a
//                             completed sweep.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_adc_seq #(
    parameter NUM_CH  = 4,             // 1..8
    parameter CH_W    = 3,
    parameter RES     = 12,
    parameter OVS_MAX = 0              // max log2(oversampling), 0..7
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              en_i,
    input  wire              cont_i,
    input  wire              trig_i,   // level request, see accept_o
    input  wire [NUM_CH-1:0] chen_i,
    input  wire [2:0]        ovs_i,    // log2(conversions per channel), <= OVS_MAX

    // SAR side
    output wire              start_o,
    input  wire              busy_i,
    input  wire              done_i,
    input  wire [RES-1:0]    data_i,
    output wire [CH_W-1:0]   ch_o,     // analog mux select (flop output)

    // results / status
    output wire              accept_o,
    output wire              busy_o,
    output wire              res_vld_o,
    output wire              res_first_o,  // first conversion of a channel group
    output wire              res_last_o,   // last  conversion of a channel group
    output wire [CH_W-1:0]   res_ch_o,
    output wire [RES-1:0]    res_data_o,
    output wire              eos_o
);

    localparam [1:0] S_IDLE  = 2'd0,
                     S_START = 2'd1,
                     S_WAIT  = 2'd2;

    reg [1:0]       st_q;
    reg [CH_W-1:0]  cur_q;
    reg             acc_q, eos_q;

    // repetition counter (oversampling); constant 0 when OVS_MAX = 0
    localparam OW = (OVS_MAX == 0) ? 1 : OVS_MAX;
    localparam [2:0] OWV = OW[2:0];
    reg  [OW-1:0]   rep_q;
    wire [OW-1:0]   nm1  = {OW{1'b1}} >> (OWV - ovs_i);   // 2^ovs_i - 1
    wire            last = (rep_q == nm1);

    //--------------------------------------------------------------------------
    // first enabled channel / next enabled channel above cur_q
    //--------------------------------------------------------------------------
    reg              first_f, nxt_f;
    reg [CH_W-1:0]   first_ch, nxt_ch;
    reg [CH_W-1:0]   idx;
    integer          i;

    always @* begin
        first_f  = 1'b0;
        first_ch = {CH_W{1'b0}};
        nxt_f    = 1'b0;
        nxt_ch   = {CH_W{1'b0}};
        idx      = {CH_W{1'b0}};
        for (i = NUM_CH-1; i >= 0; i = i - 1) begin
            idx = i[CH_W-1:0];                  // same width as cur_q
            if (chen_i[i]) begin
                first_f  = 1'b1;
                first_ch = idx;
            end
            if (chen_i[i] && (idx > cur_q)) begin
                nxt_f    = 1'b1;
                nxt_ch   = idx;
            end
        end
    end

    //--------------------------------------------------------------------------
    // State machine
    //--------------------------------------------------------------------------
    wire fin = (st_q == S_WAIT) & done_i;     // a conversion just finished

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st_q  <= S_IDLE;
            cur_q <= {CH_W{1'b0}};
            acc_q <= 1'b0;
            eos_q <= 1'b0;
            rep_q <= {OW{1'b0}};
        end else begin
            acc_q <= 1'b0;
            eos_q <= 1'b0;
            case (st_q)
                S_IDLE: begin
                    if (en_i && trig_i && first_f) begin
                        cur_q <= first_ch;
                        st_q  <= S_START;
                        acc_q <= 1'b1;
                        rep_q <= {OW{1'b0}};
                    end
                end

                S_START: begin
                    if (busy_i)       st_q <= S_WAIT;
                    else if (!en_i) begin
                        st_q  <= S_IDLE;
                        rep_q <= {OW{1'b0}};
                    end
                end

                S_WAIT: begin
                    if (fin && en_i && !last) begin
                        rep_q <= rep_q + 1'b1;           // same channel again
                        st_q  <= S_START;
                    end else if (fin) begin
                        rep_q <= {OW{1'b0}};
                        if (en_i && nxt_f) begin
                            cur_q <= nxt_ch;
                            st_q  <= S_START;
                        end else begin
                            eos_q <= en_i;
                            if (en_i && cont_i && first_f) begin
                                cur_q <= first_ch;
                                st_q  <= S_START;
                            end else begin
                                st_q  <= S_IDLE;
                            end
                        end
                    end else if (!en_i) begin
                        st_q  <= S_IDLE;
                        rep_q <= {OW{1'b0}};
                    end
                end

                default: st_q <= S_IDLE;
            endcase
        end
    end

    assign start_o    = (st_q == S_START);
    assign busy_o     = (st_q != S_IDLE);
    assign ch_o       = cur_q;
    assign accept_o   = acc_q;
    assign res_vld_o  = fin;
    assign res_first_o = (rep_q == {OW{1'b0}});
    assign res_last_o  = last;
    assign res_ch_o   = cur_q;
    assign res_data_o = data_i;
    assign eos_o      = eos_q;

    //--------------------------------------------------------------------------
    // Simulation-only protocol checks (ignored by synthesis)
    //--------------------------------------------------------------------------
`ifndef SYNTHESIS
    integer chk_err;
    initial chk_err = 0;

    // high from one clock after reset release; avoids using rst_n synchronously
    reg chk_rdy_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) chk_rdy_q <= 1'b0;
        else        chk_rdy_q <= 1'b1;
    end

    always @(posedge clk) begin
        if (chk_rdy_q) begin
            if (rep_q > nm1) begin
                chk_err <= chk_err + 1;
                $display("[%0t] nexa_adc_seq ASSERT: repetition counter beyond 2^ovs-1 (ovs_i changed mid-sweep?)", $time);
            end
            if (done_i && st_q != S_WAIT) begin
                chk_err <= chk_err + 1;
                $display("[%0t] nexa_adc_seq ASSERT: stray done from the SAR", $time);
            end
        end
    end
`endif

endmodule
