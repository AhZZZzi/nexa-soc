//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_adc_sar.v
//  Module      : nexa_adc_sar
//  Description : Digital part of a SAR ADC: sample timing + successive
//                approximation register. The analog part (sample&hold, CDAC,
//                comparator) is a separate macro reached through 3 signals:
//                smp_o (S/H track), dac_o (trial code), cmp_i (comparator).
//  Clock/Reset : clk / rst_n (async assert, active-low); advances on tick_i
//  Version     : 1.4
//  Notes       : - One bit per tick. Conversion = (smp_i+1) sample ticks +
//                  RES decision ticks. A slower tick = more DAC settling time.
//                - Only shift / AND / OR / one small down counter: no adder
//                  in the data path, no multiplier, no wide compare.
//                - 'mask_q' is one-hot and walks MSB -> LSB (no bit-index mux).
//                - cmp_i = 1 means "analog input >= trial code".
//                - CMP_SYNC = 1: cmp_i is asynchronous to clk, a 2-FF
//                  synchroniser is inserted -> tick period must be >= 3 clk
//                  (div >= 2). CMP_SYNC = 0: the macro already delivers cmp_i
//                  synchronous to clk (e.g. clocked comparator latch).
//                - en_i = 0 aborts everything (state -> IDLE) at once.
//                - done_o is a 1-clk pulse, data_o valid with it and held.
//                - smp_o / dac_o come straight from flops (no glitches towards
//                  the analog macro); smp_o falls on the same edge dac_o gets
//                  the first trial code.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_adc_sar #(
    parameter RES      = 12,           // resolution in bits, 8..16
    parameter CMP_SYNC = 1
) (
    input  wire           clk,
    input  wire           rst_n,
    input  wire           en_i,
    input  wire           tick_i,
    input  wire           start_i,     // level: held until busy_o rises
    input  wire [3:0]     smp_i,       // sample window = smp_i + 1 ticks

    // analog macro side
    output wire           smp_o,       // 1 = sample & hold tracks the input
    output wire [RES-1:0] dac_o,       // trial code for the CDAC
    input  wire           cmp_i,       // comparator result

    output wire           busy_o,
    output wire           done_o,      // 1-clk pulse
    output wire [RES-1:0] data_o
);

    //--------------------------------------------------------------------------
    // Comparator input
    //--------------------------------------------------------------------------
    wire cmp_s;

    generate
        if (CMP_SYNC != 0) begin : g_sync
            nexa_cdc_sync #(.WIDTH(1), .STAGES(2)) u_sync (
                .clk(clk), .rst_n(rst_n), .d_i(cmp_i), .q_o(cmp_s)
            );
        end else begin : g_nosync
            assign cmp_s = cmp_i;
        end
    endgenerate

    //--------------------------------------------------------------------------
    // SAR state machine
    //--------------------------------------------------------------------------
    localparam [1:0] S_IDLE = 2'd0,
                     S_SMP  = 2'd1,
                     S_CONV = 2'd2;

    localparam [RES-1:0] MSB = {1'b1, {(RES-1){1'b0}}};

    reg [1:0]     st_q;
    reg [3:0]     scnt_q;
    reg [RES-1:0] code_q;              // current trial code (drives the CDAC)
    reg [RES-1:0] mask_q;              // one-hot: bit under test
    reg [RES-1:0] data_q;
    reg           done_q;
    reg           smp_q;               // registered: glitch-free S/H control

    // keep the trial bit if the input is >= trial, drop it otherwise
    wire [RES-1:0] kept = cmp_s ? code_q : (code_q & ~mask_q);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st_q   <= S_IDLE;
            scnt_q <= 4'd0;
            code_q <= MSB;
            mask_q <= MSB;
            data_q <= {RES{1'b0}};
            done_q <= 1'b0;
            smp_q  <= 1'b0;
        end else begin
            done_q <= 1'b0;
            if (!en_i) begin
                st_q  <= S_IDLE;
                smp_q <= 1'b0;
            end else if (tick_i) begin
                case (st_q)
                    S_IDLE: begin
                        if (start_i) begin
                            st_q   <= S_SMP;
                            smp_q  <= 1'b1;
                            scnt_q <= smp_i;
                        end
                    end
                    S_SMP: begin
                        if (scnt_q == 4'd0) begin
                            st_q   <= S_CONV;
                            smp_q  <= 1'b0;
                            code_q <= MSB;
                            mask_q <= MSB;
                        end else begin
                            scnt_q <= scnt_q - 4'd1;
                        end
                    end
                    S_CONV: begin
                        if (mask_q[0]) begin           // last bit decided
                            data_q <= kept;
                            done_q <= 1'b1;
                            st_q   <= S_IDLE;
                        end else begin
                            code_q <= kept | (mask_q >> 1);
                            mask_q <= mask_q >> 1;
                        end
                    end
                    default: begin
                        st_q  <= S_IDLE;
                        smp_q <= 1'b0;
                    end
                endcase
            end
        end
    end

    assign smp_o  = smp_q;
    assign dac_o  = code_q;
    assign busy_o = (st_q != S_IDLE);
    assign done_o = done_q;
    assign data_o = data_q;

    //--------------------------------------------------------------------------
    // Simulation-only protocol checks (ignored by synthesis). chk_err counts
    // violations; the testbench reads it at the end.
    //--------------------------------------------------------------------------
`ifndef SYNTHESIS
    integer chk_err;
    reg     en_d_q;
    initial begin
        chk_err = 0;
        en_d_q  = 1'b1;
    end

    // high from one clock after reset release; avoids using rst_n synchronously
    reg chk_rdy_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) chk_rdy_q <= 1'b0;
        else        chk_rdy_q <= 1'b1;
    end

    always @(posedge clk) begin
        en_d_q <= en_i;
        if (chk_rdy_q) begin
            if (st_q == S_CONV &&
                ((mask_q == {RES{1'b0}}) || ((mask_q & (mask_q - 1'b1)) != {RES{1'b0}}))) begin
                chk_err <= chk_err + 1;
                $display("[%0t] nexa_adc_sar ASSERT: trial mask not one-hot (%b)", $time, mask_q);
            end
            if (smp_q !== (st_q == S_SMP)) begin
                chk_err <= chk_err + 1;
                $display("[%0t] nexa_adc_sar ASSERT: smp_o inconsistent with state", $time);
            end
            if (en_d_q === 1'b0 && st_q != S_IDLE) begin
                chk_err <= chk_err + 1;
                $display("[%0t] nexa_adc_sar ASSERT: still active one cycle after en_i = 0", $time);
            end
        end
    end
`endif

endmodule
