//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_vision_flow.v
//  Module      : nexa_vision_flow
//  Description : Parameterized Optical Flow engine using pipelined block-matching
//                SAD + optional parabolic sub-pixel refinement (Q8.4 fixed-point).
//                Uses portable nexa_ram_sdp buffers (easily mapped to FPGA BRAM
//                or foundry SRAM macros) and shares external sequential
//                multiplier/divider resources with the marker detector.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 2.0
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_vision_flow #(
    parameter ADDR_W     = 32,
    parameter COORD_W    = 12,
    parameter PATCH_AW   = 8,
    parameter SEARCH_AW  = 10,
    parameter PW_W       = 6,
    parameter SR_W       = 4,
    parameter SAD_W      = 24,
    parameter DIV_N_W    = 32,
    parameter DIV_D_W    = 24,
    parameter HAS_SUBPIX = 1
) (
    input  wire                  clk,
    input  wire                  rst_n,

    input  wire                  start_i,
    input  wire [ADDR_W-1:0]     prev_addr_i,
    input  wire [ADDR_W-1:0]     cur_addr_i,
    input  wire [COORD_W-1:0]    w_i,
    input  wire [COORD_W-1:0]    roi_x_i,
    input  wire [COORD_W-1:0]    roi_y_i,
    input  wire [PW_W-1:0]       pw_i,
    input  wire [PW_W-1:0]       ph_i,
    input  wire [SR_W-1:0]       sr_i,

    // Shared AXI read stream (combinational addr/words latched by nexa_vision_axi_m)
    output reg                   rd_start_o,
    output wire [ADDR_W-1:0]     rd_addr_o,
    output wire [21:0]           rd_words_o,
    input  wire                  rd_valid_i,
    input  wire [31:0]           rd_data_i,
    output wire                  rd_ready_o,
    input  wire                  rd_busy_i,
    input  wire                  axi_err_i,

    // Shared sequential multiplier (COORD_W x COORD_W)
    output reg                   mul_start_o,
    output wire [COORD_W-1:0]    mul_a_o,
    output wire [COORD_W-1:0]    mul_b_o,
    input  wire                  mul_done_i,
    input  wire [2*COORD_W-1:0]  mul_p_i,

    // Shared sequential divider (for Q8.4 subpixel refinement)
    output reg                   div_start_o,
    output wire [DIV_N_W-1:0]    div_num_o,
    output wire [DIV_D_W-1:0]    div_den_o,
    input  wire                  div_done_i,
    input  wire [DIV_N_W-1:0]    div_quo_i,

    output reg                   busy_o,
    output reg                   done_o,
    output reg                   err_o,
    output reg  [7:0]            dx_o,
    output reg  [7:0]            dy_o,
    output reg  [15:0]           dx_sub_o,       // Q8.4 signed fixed-point (dx*16 + frac)
    output reg  [15:0]           dy_sub_o,       // Q8.4 signed fixed-point (dy*16 + frac)
    output reg                   subpix_x_ok_o,
    output reg                   subpix_y_ok_o,
    output reg  [SAD_W-1:0]      min_sad_o
);

    localparam [3:0] F_IDLE      = 4'd0,
                     F_MUL_Y0    = 4'd1,
                     F_ROW_ISSUE = 4'd2,
                     F_ROW_WAIT  = 4'd3,
                     F_CAND_INIT = 4'd4,
                     F_SAD_LOOP  = 4'd5,
                     F_SAD_DRAIN = 4'd6,
                     F_CAND_CMP  = 4'd7,
                     F_SUB_NEXT  = 4'd8,
                     F_SUB_DIV   = 4'd9;

    localparam [2:0] SP_SEARCH   = 3'd0,
                     SP_XM       = 3'd1,
                     SP_XP       = 3'd2,
                     SP_YM       = 3'd3,
                     SP_YP       = 3'd4,
                     SP_DONE     = 3'd5;

    localparam SW_W = PW_W + 1;                  // search window width fits PW + 2*SR

    reg [3:0]  state_q;
    reg        phase_q;                          // 0 = PREV window, 1 = CUR patch
    reg [SW_W-1:0] row_q;
    reg [2*COORD_W-1:0] row_off_q;

    // Row unpacker (non-reset data word_q/skip_q/byte_pos_q/pix_wr_q gated by unpack_busy_q)
    reg            unpack_busy_q;
    reg [31:0]     word_q;
    reg [1:0]      lane_q;
    reg [1:0]      skip_q;
    reg [SW_W:0]   byte_pos_q;
    reg [SW_W-1:0] pix_wr_q;
    reg [SW_W-2:0] words_left_q;

    // Local RAMs (FPGA BRAM / ASIC SRAM macro portable)
    reg  [SEARCH_AW-1:0] prev_waddr_q, prev_raddr_q;
    reg  [PATCH_AW-1:0]  cur_waddr_q,  cur_raddr_q;
    wire [7:0]           prev_rdata_w, cur_rdata_w;

    wire [SW_W-1:0] sr_x2_w      = {{(SW_W-SR_W-1){1'b0}}, sr_i, 1'b0};
    wire [SW_W-1:0] sw_w         = {1'b0, pw_i} + sr_x2_w;
    wire [SW_W-1:0] sh_w         = {1'b0, ph_i} + sr_x2_w;
    wire [SW_W-1:0] cols_total_w = phase_q ? {1'b0, pw_i} : sw_w;
    wire [SW_W-1:0] rows_total_w = phase_q ? {1'b0, ph_i} : sh_w;
    wire [SR_W:0]   max_o_w      = {sr_i, 1'b0};

    wire pix_accept_w = unpack_busy_q &&
                        (byte_pos_q >= {{(SW_W-1){1'b0}}, skip_q}) &&
                        (pix_wr_q < cols_total_w);
    wire prev_we_w    = pix_accept_w && !phase_q;
    wire cur_we_w     = pix_accept_w && phase_q;

    nexa_ram_sdp #(.DATA_W(8), .ADDR_W(SEARCH_AW)) u_prev_ram (
        .clk(clk),
        .we_i(prev_we_w), .waddr_i(prev_waddr_q), .wdata_i(word_q[7:0]),
        .raddr_i(prev_raddr_q), .rdata_o(prev_rdata_w)
    );

    nexa_ram_sdp #(.DATA_W(8), .ADDR_W(PATCH_AW)) u_cur_ram (
        .clk(clk),
        .we_i(cur_we_w), .waddr_i(cur_waddr_q), .wdata_i(word_q[7:0]),
        .raddr_i(cur_raddr_q), .rdata_o(cur_rdata_w)
    );

    // Shared multiplier ports
    assign mul_a_o = phase_q ? roi_y_i : (roi_y_i - {{(COORD_W-SR_W){1'b0}}, sr_i});
    assign mul_b_o = w_i;

    // Row address & burst word count (pure combinational into AXI master)
    wire [COORD_W-1:0] x0_w            = phase_q ? roi_x_i : (roi_x_i - {{(COORD_W-SR_W){1'b0}}, sr_i});
    wire [ADDR_W-1:0]  base_w          = phase_q ? cur_addr_i : prev_addr_i;
    wire [ADDR_W-1:0]  row_byte_addr_w = base_w + {{(ADDR_W-2*COORD_W){1'b0}}, row_off_q} + {{(ADDR_W-COORD_W){1'b0}}, x0_w};
    wire [SW_W:0]      row_span_w      = {{(SW_W-1){1'b0}}, row_byte_addr_w[1:0]} + {1'b0, cols_total_w};
    wire [SW_W:0]      row_words_sum_w = row_span_w + {{(SW_W-1){1'b0}}, 2'd3};
    wire [SW_W-2:0]    row_words_w     = row_words_sum_w[SW_W:2];

    assign rd_addr_o  = {row_byte_addr_w[ADDR_W-1:2], 2'b00};
    assign rd_words_o = {{(22-(SW_W-1)){1'b0}}, row_words_w};

    // SAD pipeline & search counters
    reg [2:0]           sub_phase_q;
    reg [SR_W:0]        ox_q, oy_q;
    reg [SR_W:0]        best_ox_q, best_oy_q;
    reg [SEARCH_AW-1:0] oy_base_q, best_oy_base_q;
    reg [PW_W-1:0]      px_q, py_q;
    reg                 pipe_v1_q, pipe_v2_q;
    reg                 drain_step_q;
    reg [7:0]           diff_q;
    reg [SAD_W-1:0]     sad_acc_q;
    reg                 first_cand_q;
    reg [SR_W+1:0]      best_mag_q;

    // Sub-pixel interpolation registers
    reg [SAD_W-1:0]     sad_m_q;
    reg                 sub_axis_q;              // 0 = X axis, 1 = Y axis
    reg                 sub_neg_q;
    reg [SAD_W:0]       sub_num_q;
    reg [SAD_W:0]       sub_den_q;

    wire [7:0] abs_diff_w = (cur_rdata_w >= prev_rdata_w) ?
                            (cur_rdata_w - prev_rdata_w) :
                            (prev_rdata_w - cur_rdata_w);

    wire [SR_W:0]   abs_dx_w  = (ox_q >= {1'b0, sr_i}) ? (ox_q - {1'b0, sr_i}) : ({1'b0, sr_i} - ox_q);
    wire [SR_W:0]   abs_dy_w  = (oy_q >= {1'b0, sr_i}) ? (oy_q - {1'b0, sr_i}) : ({1'b0, sr_i} - oy_q);
    wire [SR_W+1:0] mag_w     = {1'b0, abs_dx_w} + {1'b0, abs_dy_w};

    wire [7:0] cand_dx_w = {{(8-SR_W-1){1'b0}}, ox_q} - {{(8-SR_W){1'b0}}, sr_i};
    wire [7:0] cand_dy_w = {{(8-SR_W-1){1'b0}}, oy_q} - {{(8-SR_W){1'b0}}, sr_i};

    wire cand_better_w = first_cand_q ||
                         (sad_acc_q < min_sad_o) ||
                         ((sad_acc_q == min_sad_o) && (mag_w < best_mag_q));

    // Parabolic subpixel arithmetic: denom_half = (S- + S+) - 2*S0, |delta_q4| = (8*|S- - S+|) / denom_half
    wire [SAD_W:0] sum_mp_w     = {1'b0, sad_m_q} + {1'b0, sad_acc_q};
    wire [SAD_W:0] s0_x2_w      = {min_sad_o, 1'b0};
    wire           sub_ok_geom  = (sad_m_q >= min_sad_o) && (sad_acc_q >= min_sad_o) && (sum_mp_w > s0_x2_w);
    wire [SAD_W:0] denom_half_w = sum_mp_w - s0_x2_w;
    wire [SAD_W-1:0] diff_mp_w  = (sad_m_q >= sad_acc_q) ? (sad_m_q - sad_acc_q) : (sad_acc_q - sad_m_q);

    assign div_num_o = {{(DIV_N_W-SAD_W-1){1'b0}}, sub_num_q};
    assign div_den_o = sub_den_q[DIV_D_W-1:0];

    wire [4:0] quo_clamped = (div_quo_i > {{(DIV_N_W-4){1'b0}}, 4'd8}) ? 5'd8 : div_quo_i[4:0];
    wire [15:0] frac_s16   = sub_neg_q ? (-{11'd0, quo_clamped}) : {11'd0, quo_clamped};

    assign rd_ready_o = (state_q == F_ROW_WAIT) && !unpack_busy_q;

    wire _unused_ok = &{1'b0, row_words_sum_w[1:0], div_quo_i[DIV_N_W-1:5], sub_den_q[SAD_W], diff_mp_w[SAD_W-1:SAD_W-2]};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_q        <= F_IDLE;
            phase_q        <= 1'b0;
            row_q          <= {SW_W{1'b0}};
            unpack_busy_q  <= 1'b0;
            lane_q         <= 2'd0;
            words_left_q   <= {(SW_W-1){1'b0}};
            prev_waddr_q   <= {SEARCH_AW{1'b0}};
            prev_raddr_q   <= {SEARCH_AW{1'b0}};
            cur_waddr_q    <= {PATCH_AW{1'b0}};
            cur_raddr_q    <= {PATCH_AW{1'b0}};
            mul_start_o    <= 1'b0;
            div_start_o    <= 1'b0;
            rd_start_o     <= 1'b0;
            sub_phase_q    <= SP_SEARCH;
            ox_q           <= {(SR_W+1){1'b0}};
            oy_q           <= {(SR_W+1){1'b0}};
            best_ox_q      <= {(SR_W+1){1'b0}};
            best_oy_q      <= {(SR_W+1){1'b0}};
            px_q           <= {PW_W{1'b0}};
            py_q           <= {PW_W{1'b0}};
            pipe_v1_q      <= 1'b0;
            pipe_v2_q      <= 1'b0;
            drain_step_q   <= 1'b0;
            sad_acc_q      <= {SAD_W{1'b0}};
            first_cand_q   <= 1'b0;
            sub_axis_q     <= 1'b0;
            sub_neg_q      <= 1'b0;
            busy_o         <= 1'b0;
            done_o         <= 1'b0;
            err_o          <= 1'b0;
            dx_o           <= 8'd0;
            dy_o           <= 8'd0;
            dx_sub_o       <= 16'd0;
            dy_sub_o       <= 16'd0;
            subpix_x_ok_o  <= 1'b0;
            subpix_y_ok_o  <= 1'b0;
            min_sad_o      <= {SAD_W{1'b0}};
        end else begin
            mul_start_o <= 1'b0;
            div_start_o <= 1'b0;
            rd_start_o  <= 1'b0;
            done_o      <= 1'b0;

            case (state_q)
                F_IDLE: begin
                    if (start_i) begin
                        busy_o        <= 1'b1;
                        err_o         <= 1'b0;
                        phase_q       <= 1'b0;
                        row_q         <= {SW_W{1'b0}};
                        prev_waddr_q  <= {SEARCH_AW{1'b0}};
                        cur_waddr_q   <= {PATCH_AW{1'b0}};
                        dx_o          <= 8'd0;
                        dy_o          <= 8'd0;
                        dx_sub_o      <= 16'd0;
                        dy_sub_o      <= 16'd0;
                        subpix_x_ok_o <= 1'b0;
                        subpix_y_ok_o <= 1'b0;
                        min_sad_o     <= {SAD_W{1'b1}};
                        mul_start_o   <= 1'b1;
                        state_q       <= F_MUL_Y0;
                    end
                end

                F_MUL_Y0: begin
                    if (mul_done_i) begin
                        state_q <= F_ROW_ISSUE;
                    end
                end

                F_ROW_ISSUE: begin
                    words_left_q  <= row_words_w;
                    unpack_busy_q <= 1'b0;
                    rd_start_o    <= 1'b1;
                    state_q       <= F_ROW_WAIT;
                end

                F_ROW_WAIT: begin
                    if (!unpack_busy_q) begin
                        if (rd_valid_i && (words_left_q != {(SW_W-1){1'b0}})) begin
                            lane_q        <= 2'd0;
                            unpack_busy_q <= 1'b1;
                            words_left_q  <= words_left_q - {{(SW_W-2){1'b0}}, 1'b1};
                        end else if ((words_left_q == {(SW_W-1){1'b0}}) && !rd_busy_i) begin
                            if (axi_err_i) begin
                                err_o   <= 1'b1;
                                busy_o  <= 1'b0;
                                done_o  <= 1'b1;
                                state_q <= F_IDLE;
                            end else if ((row_q + {{(SW_W-1){1'b0}}, 1'b1}) < rows_total_w) begin
                                row_q   <= row_q + {{(SW_W-1){1'b0}}, 1'b1};
                                state_q <= F_ROW_ISSUE;
                            end else if (!phase_q) begin
                                phase_q     <= 1'b1;
                                row_q       <= {SW_W{1'b0}};
                                mul_start_o <= 1'b1;
                                state_q     <= F_MUL_Y0;
                            end else begin
                                sub_phase_q  <= SP_SEARCH;
                                ox_q         <= {(SR_W+1){1'b0}};
                                oy_q         <= {(SR_W+1){1'b0}};
                                oy_base_q    <= {SEARCH_AW{1'b0}};
                                first_cand_q <= 1'b1;
                                state_q      <= F_CAND_INIT;
                            end
                        end
                    end else begin
                        if (pix_accept_w) begin
                            if (!phase_q) prev_waddr_q <= prev_waddr_q + {{(SEARCH_AW-1){1'b0}}, 1'b1};
                            else          cur_waddr_q  <= cur_waddr_q  + {{(PATCH_AW-1){1'b0}}, 1'b1};
                        end
                        if (lane_q == 2'd3) unpack_busy_q <= 1'b0;
                        else                lane_q        <= lane_q + 2'd1;
                    end
                end

                F_CAND_INIT: begin
                    px_q         <= {PW_W{1'b0}};
                    py_q         <= {PW_W{1'b0}};
                    cur_raddr_q  <= {PATCH_AW{1'b0}};
                    prev_raddr_q <= oy_base_q + {{(SEARCH_AW-(SR_W+1)){1'b0}}, ox_q};
                    sad_acc_q    <= {SAD_W{1'b0}};
                    pipe_v1_q    <= 1'b0;
                    pipe_v2_q    <= 1'b0;
                    state_q      <= F_SAD_LOOP;
                end

                F_SAD_LOOP: begin
                    if (pipe_v2_q) sad_acc_q <= sad_acc_q + {{(SAD_W-8){1'b0}}, diff_q};
                    pipe_v2_q <= pipe_v1_q;
                    pipe_v1_q <= 1'b1;
                    if ((px_q + {{(PW_W-1){1'b0}}, 1'b1}) < pw_i) begin
                        px_q         <= px_q + {{(PW_W-1){1'b0}}, 1'b1};
                        cur_raddr_q  <= cur_raddr_q  + {{(PATCH_AW-1){1'b0}}, 1'b1};
                        prev_raddr_q <= prev_raddr_q + {{(SEARCH_AW-1){1'b0}}, 1'b1};
                    end else if ((py_q + {{(PW_W-1){1'b0}}, 1'b1}) < ph_i) begin
                        px_q         <= {PW_W{1'b0}};
                        py_q         <= py_q + {{(PW_W-1){1'b0}}, 1'b1};
                        cur_raddr_q  <= cur_raddr_q  + {{(PATCH_AW-1){1'b0}}, 1'b1};
                        prev_raddr_q <= prev_raddr_q + {{(SEARCH_AW-1){1'b0}}, 1'b1} +
                                        {{(SEARCH_AW-SW_W){1'b0}}, sr_x2_w};
                    end else begin
                        drain_step_q <= 1'b0;
                        state_q      <= F_SAD_DRAIN;
                    end
                end

                F_SAD_DRAIN: begin
                    if (pipe_v2_q) sad_acc_q <= sad_acc_q + {{(SAD_W-8){1'b0}}, diff_q};
                    pipe_v2_q <= pipe_v1_q;
                    pipe_v1_q <= 1'b0;
                    if (!drain_step_q) drain_step_q <= 1'b1;
                    else               state_q      <= F_CAND_CMP;
                end

                F_CAND_CMP: begin
                    if (sub_phase_q == SP_SEARCH) begin
                        if (cand_better_w) begin
                            min_sad_o      <= sad_acc_q;
                            dx_o           <= cand_dx_w;
                            dy_o           <= cand_dy_w;
                            best_ox_q      <= ox_q;
                            best_oy_q      <= oy_q;
                            best_oy_base_q <= oy_base_q;
                            first_cand_q   <= 1'b0;
                        end
                        if (ox_q < max_o_w) begin
                            ox_q    <= ox_q + {{SR_W{1'b0}}, 1'b1};
                            state_q <= F_CAND_INIT;
                        end else if (oy_q < max_o_w) begin
                            ox_q      <= {(SR_W+1){1'b0}};
                            oy_q      <= oy_q + {{SR_W{1'b0}}, 1'b1};
                            oy_base_q <= oy_base_q + {{(SEARCH_AW-SW_W){1'b0}}, sw_w};
                            state_q   <= F_CAND_INIT;
                        end else if (HAS_SUBPIX != 0) begin
                            sub_phase_q <= SP_XM;
                            state_q     <= F_SUB_NEXT;
                        end else begin
                            busy_o  <= 1'b0;
                            done_o  <= 1'b1;
                            state_q <= F_IDLE;
                        end
                    end else if (sub_phase_q == SP_XM) begin
                        ox_q        <= best_ox_q + {{SR_W{1'b0}}, 1'b1};
                        oy_base_q   <= best_oy_base_q;
                        sub_phase_q <= SP_XP;
                        state_q     <= F_CAND_INIT;
                    end else if (sub_phase_q == SP_XP) begin
                        if (sub_ok_geom) begin
                            sub_axis_q  <= 1'b0;
                            sub_neg_q   <= (sad_m_q < sad_acc_q);
                            div_start_o <= 1'b1;
                            state_q     <= F_SUB_DIV;
                        end else begin
                            sub_phase_q <= SP_YM;
                            state_q     <= F_SUB_NEXT;
                        end
                    end else if (sub_phase_q == SP_YM) begin
                        ox_q        <= best_ox_q;
                        oy_base_q   <= best_oy_base_q + {{(SEARCH_AW-SW_W){1'b0}}, sw_w};
                        sub_phase_q <= SP_YP;
                        state_q     <= F_CAND_INIT;
                    end else begin // SP_YP
                        if (sub_ok_geom) begin
                            sub_axis_q  <= 1'b1;
                            sub_neg_q   <= (sad_m_q < sad_acc_q);
                            div_start_o <= 1'b1;
                            state_q     <= F_SUB_DIV;
                        end else begin
                            sub_phase_q <= SP_DONE;
                            state_q     <= F_SUB_NEXT;
                        end
                    end
                end

                F_SUB_NEXT: begin
                    case (sub_phase_q)
                        SP_XM: begin
                            dx_sub_o <= {{4{dx_o[7]}}, dx_o, 4'b0000};
                            dy_sub_o <= {{4{dy_o[7]}}, dy_o, 4'b0000};
                            if ((best_ox_q != {(SR_W+1){1'b0}}) && (best_ox_q < max_o_w)) begin
                                ox_q      <= best_ox_q - {{SR_W{1'b0}}, 1'b1};
                                oy_base_q <= best_oy_base_q;
                                state_q   <= F_CAND_INIT;
                            end else begin
                                sub_phase_q <= SP_YM;
                            end
                        end
                        SP_YM: begin
                            if ((best_oy_q != {(SR_W+1){1'b0}}) && (best_oy_q < max_o_w)) begin
                                ox_q      <= best_ox_q;
                                oy_base_q <= best_oy_base_q - {{(SEARCH_AW-SW_W){1'b0}}, sw_w};
                                state_q   <= F_CAND_INIT;
                            end else begin
                                sub_phase_q <= SP_DONE;
                            end
                        end
                        default: begin
                            busy_o  <= 1'b0;
                            done_o  <= 1'b1;
                            state_q <= F_IDLE;
                        end
                    endcase
                end

                F_SUB_DIV: begin
                    if (div_done_i) begin
                        if (!sub_axis_q) begin
                            dx_sub_o      <= {{4{dx_o[7]}}, dx_o, 4'b0000} + frac_s16;
                            subpix_x_ok_o <= 1'b1;
                            sub_phase_q   <= SP_YM;
                            state_q       <= F_SUB_NEXT;
                        end else begin
                            dy_sub_o      <= {{4{dy_o[7]}}, dy_o, 4'b0000} + frac_s16;
                            subpix_y_ok_o <= 1'b1;
                            sub_phase_q   <= SP_DONE;
                            state_q       <= F_SUB_NEXT;
                        end
                    end
                end

                default: state_q <= F_IDLE;
            endcase
        end
    end

    // Non-reset datapath registers (gated by FSM states/flags)
    always @(posedge clk) begin
        if ((state_q == F_MUL_Y0) && mul_done_i) begin
            row_off_q <= mul_p_i;
        end else if (state_q == F_ROW_ISSUE) begin
            skip_q     <= row_byte_addr_w[1:0];
            byte_pos_q <= {(SW_W+1){1'b0}};
            pix_wr_q   <= {SW_W{1'b0}};
        end else if (state_q == F_ROW_WAIT) begin
            if (!unpack_busy_q) begin
                if (rd_valid_i && (words_left_q != {(SW_W-1){1'b0}})) begin
                    word_q <= rd_data_i;
                end else if (axi_err_i == 1'b0 && (words_left_q == {(SW_W-1){1'b0}}) && !rd_busy_i &&
                             ((row_q + {{(SW_W-1){1'b0}}, 1'b1}) < rows_total_w)) begin
                    row_off_q <= row_off_q + {{COORD_W{1'b0}}, w_i};
                end
            end else begin
                if (pix_accept_w) pix_wr_q <= pix_wr_q + {{(SW_W-1){1'b0}}, 1'b1};
                word_q     <= {8'd0, word_q[31:8]};
                byte_pos_q <= byte_pos_q + {{SW_W{1'b0}}, 1'b1};
            end
        end

        if (((state_q == F_SAD_LOOP) || (state_q == F_SAD_DRAIN)) && pipe_v1_q) begin
            diff_q <= abs_diff_w;
        end

        if ((state_q == F_CAND_INIT) && (sub_phase_q == SP_SEARCH)) begin
            // no-op: keep oy_base_q managed above
        end
        if ((state_q == F_ROW_WAIT) && !unpack_busy_q && (words_left_q == {(SW_W-1){1'b0}}) &&
            !rd_busy_i && !axi_err_i && ((row_q + {{(SW_W-1){1'b0}}, 1'b1}) >= rows_total_w) && phase_q) begin
            best_mag_q <= {(SR_W+2){1'b1}};
        end else if ((state_q == F_CAND_CMP) && (sub_phase_q == SP_SEARCH) && cand_better_w) begin
            best_mag_q <= mag_w;
        end

        if ((state_q == F_CAND_CMP) && ((sub_phase_q == SP_XM) || (sub_phase_q == SP_YM))) begin
            sad_m_q <= sad_acc_q;
        end
        if ((state_q == F_CAND_CMP) && ((sub_phase_q == SP_XP) || (sub_phase_q == SP_YP)) && sub_ok_geom) begin
            sub_num_q <= {diff_mp_w[SAD_W-3:0], 3'b000} + {1'b0, denom_half_w[SAD_W:1]};
            sub_den_q <= denom_half_w;
        end
    end

endmodule
