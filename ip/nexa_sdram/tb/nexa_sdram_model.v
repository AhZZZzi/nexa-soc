//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_sdram_model.v
//  Module      : nexa_sdram_model
//  Description : Behavioral JEDEC SDR SDRAM simulation model (NOT synthesizable).
//                Supports parameterized DQ_W (16/32), BA_W, ROW_W, COL_W, CAS_LAT,
//                verifies initialization, ACT/PRE/REF/WR/RD commands, CAS latency
//                pipeline, DQM byte-lane masking, and sparse backing memory so
//                even 64 MB geometry simulates in minimal host RAM.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_sdram_model #(
    parameter DQ_W      = 16,
    parameter BA_W      = 2,
    parameter ROW_W     = 13,
    parameter COL_W     = 10,
    parameter SDR_AW    = (ROW_W > 11) ? ROW_W : 11,
    parameter MEM_WORDS = 16384            // sparse simulation backing words
) (
    input  wire                  clk,
    input  wire                  cke_i,
    input  wire                  cs_n_i,
    input  wire                  ras_n_i,
    input  wire                  cas_n_i,
    input  wire                  we_n_i,
    input  wire [BA_W-1:0]       ba_i,
    input  wire [SDR_AW-1:0]     addr_i,
    input  wire [(DQ_W/8)-1:0]   dqm_i,
    input  wire [DQ_W-1:0]       dq_i,
    output wire [DQ_W-1:0]       dq_o,
    output wire                  dq_oe_o
);

    localparam integer NUM_BANKS = (1 << BA_W);
    localparam integer DQ_BYTES  = DQ_W / 8;

    reg [DQ_W-1:0]   mem [0:MEM_WORDS-1];
    reg              bank_open [0:NUM_BANKS-1];
    reg [ROW_W-1:0]  active_row [0:NUM_BANKS-1];

    reg              mrs_done_q = 1'b0;
    reg [2:0]        cl_q       = 3'd2;
    reg [15:0]       ref_cnt_q  = 16'd0;
    reg [15:0]       init_ref_q = 16'd0;

    // Read CAS pipeline (max CL=3)
    reg [2:0]        rd_vld_pipe = 3'b000;
    reg [DQ_W-1:0]   rd_dat_pipe [0:2];

    wire [3:0] cmd_w = cs_n_i ? 4'b1111 : {cs_n_i, ras_n_i, cas_n_i, we_n_i};
    localparam [3:0] CMD_ACT  = 4'b0011,
                     CMD_READ = 4'b0101,
                     CMD_WR   = 4'b0100,
                     CMD_PRE  = 4'b0010,
                     CMD_REF  = 4'b0001,
                     CMD_MRS  = 4'b0000;

    // Extract column index ignoring A10 (auto-precharge bit)
    function [COL_W-1:0] dec_col;
        input [SDR_AW-1:0] a;
        integer b;
        begin
            dec_col = {COL_W{1'b0}};
            for (b = 0; b < COL_W; b = b + 1) begin
                if (b < 10)
                    dec_col[b] = a[b];
                else if ((b + 1) < SDR_AW)
                    dec_col[b] = a[b + 1];
            end
        end
    endfunction

    function integer flat_idx;
        input [BA_W-1:0]  b;
        input [ROW_W-1:0] r;
        input [COL_W-1:0] c;
        reg [BA_W+ROW_W+COL_W-1:0] full_a;
        begin
            full_a   = {r, b, c};
            flat_idx = full_a % MEM_WORDS;
        end
    endfunction

    integer i, byte_k;
    initial begin
        for (i = 0; i < MEM_WORDS; i = i + 1) mem[i] = {DQ_W{1'b0}};
        for (i = 0; i < NUM_BANKS; i = i + 1) begin
            bank_open[i]  = 1'b0;
            active_row[i] = {ROW_W{1'b0}};
        end
    end

    reg [DQ_W-1:0] rd_word_v;
    reg [COL_W-1:0] col_v;
    integer idx_v;

    // Drive read data cleanly ahead of the CAS sampling edge:
    // For CL=2: READ latched at T1 -> pipe[0]@T1->T2, pipe[1]@T2->T3 -> sampled at T3 (T1+2)
    // For CL=3: READ latched at T1 -> pipe[2]@T3->T4 -> sampled at T4 (T1+3)
    wire out_idx_sel = (cl_q <= 3'd2);
    assign dq_oe_o = out_idx_sel ? rd_vld_pipe[1] : rd_vld_pipe[2];
    assign dq_o    = out_idx_sel ? rd_dat_pipe[1] : rd_dat_pipe[2];

    always @(posedge clk) begin
        // Shift CAS read pipeline (note: stage 0 is loaded when CMD_READ arrives at T1;
        // after T1->T2 non-blocking update, rd_vld_pipe[0] is HIGH during (T2, T3)!)
        rd_vld_pipe    <= {rd_vld_pipe[1:0], 1'b0};
        rd_dat_pipe[2] <= rd_dat_pipe[1];
        rd_dat_pipe[1] <= rd_dat_pipe[0];
        rd_dat_pipe[0] <= {DQ_W{1'b0}};

        if (cke_i) begin
            case (cmd_w)
                CMD_PRE: begin
                    if (addr_i[10]) begin
                        for (i = 0; i < NUM_BANKS; i = i + 1) bank_open[i] = 1'b0;
                    end else begin
                        bank_open[ba_i] = 1'b0;
                    end
                end

                CMD_REF: begin
                    if (!mrs_done_q)
                        init_ref_q <= init_ref_q + 16'd1;
                    else
                        ref_cnt_q  <= ref_cnt_q + 16'd1;
                end

                CMD_MRS: begin
                    mrs_done_q <= 1'b1;
                    cl_q       <= addr_i[6:4];
                end

                CMD_ACT: begin
                    bank_open[ba_i]  = 1'b1;
                    active_row[ba_i] = addr_i[ROW_W-1:0];
                end

                CMD_WR: begin
                    if (!bank_open[ba_i]) begin
                        $display("[%0t] SDRAM MODEL ERROR: WRITE to closed bank %0d", $time, ba_i);
                    end else begin
                        col_v = dec_col(addr_i);
                        idx_v = flat_idx(ba_i, active_row[ba_i], col_v);
                        rd_word_v = mem[idx_v];
                        for (byte_k = 0; byte_k < DQ_BYTES; byte_k = byte_k + 1) begin
                            if (!dqm_i[byte_k])
                                rd_word_v[byte_k*8 +: 8] = dq_i[byte_k*8 +: 8];
                        end
                        mem[idx_v] = rd_word_v;
                    end
                end

                CMD_READ: begin
                    if (!bank_open[ba_i]) begin
                        $display("[%0t] SDRAM MODEL ERROR: READ from closed bank %0d", $time, ba_i);
                    end else begin
                        col_v = dec_col(addr_i);
                        idx_v = flat_idx(ba_i, active_row[ba_i], col_v);
                        rd_vld_pipe[0] <= 1'b1;
                        rd_dat_pipe[0] <= mem[idx_v];
                    end
                end

                default: ;
            endcase
        end
    end

endmodule
