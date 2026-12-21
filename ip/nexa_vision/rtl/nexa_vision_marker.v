//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_vision_marker.v
//  Module      : nexa_vision_marker
//  Description : Parameterized landing-marker / fiducial detector.
//                Streams 8-bit pixels (4 per 32-bit word) over AXI4, supports
//                dark, bright, and optional band-pass thresholding inside full
//                frame or an optional ROI crop window, accumulates area, sums,
//                bounding box and min/max intensity, and computes centroid using
//                the shared sequential multiplier/divider.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 2.0
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_vision_marker #(
    parameter ADDR_W         = 32,
    parameter COORD_W        = 12,
    parameter AREA_W         = 24,
    parameter DIV_N_W        = 32,
    parameter DIV_D_W        = 24,
    parameter HAS_MARKER_ROI = 1
) (
    input  wire                  clk,
    input  wire                  rst_n,

    input  wire                  start_i,
    input  wire [ADDR_W-1:0]     cur_addr_i,
    input  wire [COORD_W-1:0]    w_i,
    input  wire [COORD_W-1:0]    h_i,
    input  wire [7:0]            thresh_i,
    input  wire [7:0]            thresh2_i,
    input  wire                  polarity_i,
    input  wire                  band_en_i,
    input  wire [15:0]           min_area_i,
    input  wire [COORD_W-1:0]    roi_x_i,
    input  wire [COORD_W-1:0]    roi_y_i,
    input  wire [COORD_W-1:0]    roi_w_i,
    input  wire [COORD_W-1:0]    roi_h_i,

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

    // Shared sequential divider
    output reg                   div_start_o,
    output wire [DIV_N_W-1:0]    div_num_o,
    output wire [DIV_D_W-1:0]    div_den_o,
    input  wire                  div_done_i,
    input  wire [DIV_N_W-1:0]    div_quo_i,

    output reg                   busy_o,
    output reg                   done_o,
    output reg                   err_o,
    output reg                   found_o,
    output reg  [COORD_W-1:0]    cx_o,
    output reg  [COORD_W-1:0]    cy_o,
    output reg  [AREA_W-1:0]     area_o,
    output reg  [COORD_W-1:0]    xmin_o,
    output reg  [COORD_W-1:0]    xmax_o,
    output reg  [COORD_W-1:0]    ymin_o,
    output reg  [COORD_W-1:0]    ymax_o,
    output reg  [7:0]            min_pix_o,
    output reg  [7:0]            max_pix_o
);

    localparam [2:0] M_IDLE  = 3'd0,
                     M_MUL0  = 3'd1,
                     M_MUL1  = 3'd2,
                     M_SCAN  = 3'd3,
                     M_DIV_X = 3'd4,
                     M_DIV_Y = 3'd5;

    reg [2:0]            state_q;
    reg                  roi_active_q;
    reg [21:0]           words_left_q, words_total_q;
    reg [2*COORD_W-1:0]  start_word_off_q;
    reg [COORD_W-1:0]    x_q, y_q;

    // Stage 1 pipeline registers
    reg                  s1_valid_q;
    reg [3:0]            s1_hit_q;
    reg [COORD_W-1:0]    s1_x_q, s1_y_q;
    reg [7:0]            s1_min_q, s1_max_q;

    // Stage 2 accumulators
    reg                  seen_q;
    reg [DIV_N_W-1:0]    sum_x_q, sum_y_q;
    reg                  div_sel_y_q;

    wire [COORD_W-1:0] scan_h_w = (HAS_MARKER_ROI && roi_active_q) ? roi_h_i : h_i;

    // Shared multiplier: step 0 = (w>>2)*scan_h, step 1 = (w>>2)*roi_y
    assign mul_a_o = {2'b00, w_i[COORD_W-1:2]};
    assign mul_b_o = (state_q == M_MUL1) ? roi_y_i : scan_h_w;

    assign rd_addr_o  = cur_addr_i + {{(ADDR_W-2*COORD_W-2){1'b0}}, start_word_off_q, 2'b00};
    assign rd_words_o = words_total_q;

    assign div_num_o = div_sel_y_q ? sum_y_q : sum_x_q;
    assign div_den_o = (area_o != {AREA_W{1'b0}}) ? area_o : {{(AREA_W-1){1'b0}}, 1'b1};

    // Stage 0: 4 parallel pixel threshold & ROI comparisons
    wire [7:0] p0 = rd_data_i[7:0];
    wire [7:0] p1 = rd_data_i[15:8];
    wire [7:0] p2 = rd_data_i[23:16];
    wire [7:0] p3 = rd_data_i[31:24];

    wire [3:0] thr_hit_w;
    wire [3:0] roi_mask_w;
    generate
        if (HAS_MARKER_ROI != 0) begin : g_roi_thr
            wire [COORD_W-1:0] roi_x_end = roi_x_i + roi_w_i;
            assign thr_hit_w = {
                band_en_i ? ((p3 >= thresh_i) && (p3 <= thresh2_i)) : (polarity_i ? (p3 >= thresh_i) : (p3 <= thresh_i)),
                band_en_i ? ((p2 >= thresh_i) && (p2 <= thresh2_i)) : (polarity_i ? (p2 >= thresh_i) : (p2 <= thresh_i)),
                band_en_i ? ((p1 >= thresh_i) && (p1 <= thresh2_i)) : (polarity_i ? (p1 >= thresh_i) : (p1 <= thresh_i)),
                band_en_i ? ((p0 >= thresh_i) && (p0 <= thresh2_i)) : (polarity_i ? (p0 >= thresh_i) : (p0 <= thresh_i))
            };
            assign roi_mask_w = {
                !roi_active_q || (((x_q + {{(COORD_W-2){1'b0}}, 2'd3}) >= roi_x_i) && ((x_q + {{(COORD_W-2){1'b0}}, 2'd3}) < roi_x_end)),
                !roi_active_q || (((x_q + {{(COORD_W-2){1'b0}}, 2'd2}) >= roi_x_i) && ((x_q + {{(COORD_W-2){1'b0}}, 2'd2}) < roi_x_end)),
                !roi_active_q || (((x_q + {{(COORD_W-2){1'b0}}, 2'd1}) >= roi_x_i) && ((x_q + {{(COORD_W-2){1'b0}}, 2'd1}) < roi_x_end)),
                !roi_active_q || ((x_q >= roi_x_i) && (x_q < roi_x_end))
            };
        end else begin : g_basic_thr
            assign thr_hit_w = {
                polarity_i ? (p3 >= thresh_i) : (p3 <= thresh_i),
                polarity_i ? (p2 >= thresh_i) : (p2 <= thresh_i),
                polarity_i ? (p1 >= thresh_i) : (p1 <= thresh_i),
                polarity_i ? (p0 >= thresh_i) : (p0 <= thresh_i)
            };
            assign roi_mask_w = 4'b1111;
        end
    endgenerate

    wire [3:0] hit_w = thr_hit_w & roi_mask_w;

    // Stage 0 min/max across hit pixels in the 4-pixel word
    wire [7:0] min01_w = (hit_w[0] && hit_w[1]) ? ((p0 < p1) ? p0 : p1) : (hit_w[0] ? p0 : p1);
    wire       h01_w   = hit_w[0] | hit_w[1];
    wire [7:0] min23_w = (hit_w[2] && hit_w[3]) ? ((p2 < p3) ? p2 : p3) : (hit_w[2] ? p2 : p3);
    wire       h23_w   = hit_w[2] | hit_w[3];
    wire [7:0] wmin_w  = (h01_w && h23_w) ? ((min01_w < min23_w) ? min01_w : min23_w) : (h01_w ? min01_w : min23_w);

    wire [7:0] max01_w = (hit_w[0] && hit_w[1]) ? ((p0 > p1) ? p0 : p1) : (hit_w[0] ? p0 : p1);
    wire [7:0] max23_w = (hit_w[2] && hit_w[3]) ? ((p2 > p3) ? p2 : p3) : (hit_w[2] ? p2 : p3);
    wire [7:0] wmax_w  = (h01_w && h23_w) ? ((max01_w > max23_w) ? max01_w : max23_w) : (h01_w ? max01_w : max23_w);

    // Stage 1 reduction
    wire [2:0] s1_cnt = {2'd0, s1_hit_q[0]} + {2'd0, s1_hit_q[1]} +
                        {2'd0, s1_hit_q[2]} + {2'd0, s1_hit_q[3]};
    wire       s1_any = |s1_hit_q;

    reg [COORD_W+1:0] x_mul, y_mul;
    always @* begin
        case (s1_cnt)
            3'd1:    begin x_mul = {2'd0, s1_x_q};                         y_mul = {2'd0, s1_y_q}; end
            3'd2:    begin x_mul = {1'b0, s1_x_q, 1'b0};                   y_mul = {1'b0, s1_y_q, 1'b0}; end
            3'd3:    begin x_mul = {1'b0, s1_x_q, 1'b0} + {2'd0, s1_x_q};  y_mul = {1'b0, s1_y_q, 1'b0} + {2'd0, s1_y_q}; end
            3'd4:    begin x_mul = {s1_x_q, 2'b00};                        y_mul = {s1_y_q, 2'b00}; end
            default: begin x_mul = {(COORD_W+2){1'b0}};                    y_mul = {(COORD_W+2){1'b0}}; end
        endcase
    end

    wire [2:0] dx_off = (s1_hit_q[1] ? 3'd1 : 3'd0) +
                        (s1_hit_q[2] ? 3'd2 : 3'd0) +
                        (s1_hit_q[3] ? 3'd3 : 3'd0);
    wire [COORD_W+1:0] word_sum_x = x_mul + {{(COORD_W-1){1'b0}}, dx_off};

    wire [1:0] first_lane = s1_hit_q[0] ? 2'd0 :
                            s1_hit_q[1] ? 2'd1 :
                            s1_hit_q[2] ? 2'd2 : 2'd3;
    wire [1:0] last_lane  = s1_hit_q[3] ? 2'd3 :
                            s1_hit_q[2] ? 2'd2 :
                            s1_hit_q[1] ? 2'd1 : 2'd0;
    wire [COORD_W-1:0] cand_xmin = s1_x_q + {{(COORD_W-2){1'b0}}, first_lane};
    wire [COORD_W-1:0] cand_xmax = s1_x_q + {{(COORD_W-2){1'b0}}, last_lane};

    assign rd_ready_o = (state_q == M_SCAN);

    wire [31:0] mul_p_ext = {{(32-2*COORD_W){1'b0}}, mul_p_i};

    wire _unused_ok = &{1'b0, mul_p_ext[31:22], div_quo_i[DIV_N_W-1:COORD_W]};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_q      <= M_IDLE;
            roi_active_q <= 1'b0;
            words_left_q <= 22'd0;
            x_q          <= {COORD_W{1'b0}};
            y_q          <= {COORD_W{1'b0}};
            s1_valid_q   <= 1'b0;
            seen_q       <= 1'b0;
            div_sel_y_q  <= 1'b0;
            mul_start_o  <= 1'b0;
            div_start_o  <= 1'b0;
            rd_start_o   <= 1'b0;
            busy_o       <= 1'b0;
            done_o       <= 1'b0;
            err_o        <= 1'b0;
            found_o      <= 1'b0;
            cx_o         <= {COORD_W{1'b0}};
            cy_o         <= {COORD_W{1'b0}};
            area_o       <= {AREA_W{1'b0}};
            xmin_o       <= {COORD_W{1'b0}};
            xmax_o       <= {COORD_W{1'b0}};
            ymin_o       <= {COORD_W{1'b0}};
            ymax_o       <= {COORD_W{1'b0}};
            min_pix_o    <= 8'd0;
            max_pix_o    <= 8'd0;
        end else begin
            mul_start_o <= 1'b0;
            div_start_o <= 1'b0;
            rd_start_o  <= 1'b0;
            done_o      <= 1'b0;
            s1_valid_q  <= 1'b0;

            if (s1_valid_q && s1_any) begin
                seen_q <= 1'b1;
                area_o <= area_o + {{(AREA_W-3){1'b0}}, s1_cnt};
                if (!seen_q || (cand_xmin < xmin_o))   xmin_o    <= cand_xmin;
                if (!seen_q || (cand_xmax > xmax_o))   xmax_o    <= cand_xmax;
                if (!seen_q || (s1_y_q    < ymin_o))   ymin_o    <= s1_y_q;
                if (!seen_q || (s1_y_q    > ymax_o))   ymax_o    <= s1_y_q;
                if (!seen_q || (s1_min_q  < min_pix_o)) min_pix_o <= s1_min_q;
                if (!seen_q || (s1_max_q  > max_pix_o)) max_pix_o <= s1_max_q;
            end

            case (state_q)
                M_IDLE: begin
                    if (start_i) begin
                        busy_o       <= 1'b1;
                        err_o        <= 1'b0;
                        found_o      <= 1'b0;
                        seen_q       <= 1'b0;
                        roi_active_q <= (HAS_MARKER_ROI != 0) && (roi_w_i != {COORD_W{1'b0}});
                        area_o       <= {AREA_W{1'b0}};
                        cx_o         <= {COORD_W{1'b0}};
                        cy_o         <= {COORD_W{1'b0}};
                        xmin_o       <= {COORD_W{1'b0}};
                        xmax_o       <= {COORD_W{1'b0}};
                        ymin_o       <= {COORD_W{1'b0}};
                        ymax_o       <= {COORD_W{1'b0}};
                        min_pix_o    <= 8'd0;
                        max_pix_o    <= 8'd0;
                        x_q          <= {COORD_W{1'b0}};
                        y_q          <= ((HAS_MARKER_ROI != 0) && (roi_w_i != {COORD_W{1'b0}})) ? roi_y_i : {COORD_W{1'b0}};
                        mul_start_o  <= 1'b1;
                        state_q      <= M_MUL0;
                    end
                end

                M_MUL0: begin
                    if (mul_done_i) begin
                        words_left_q <= mul_p_ext[21:0];
                        if ((HAS_MARKER_ROI != 0) && roi_active_q && (roi_y_i != {COORD_W{1'b0}})) begin
                            mul_start_o <= 1'b1;
                            state_q     <= M_MUL1;
                        end else begin
                            rd_start_o <= 1'b1;
                            state_q    <= M_SCAN;
                        end
                    end
                end

                M_MUL1: begin
                    if (mul_done_i) begin
                        rd_start_o <= 1'b1;
                        state_q    <= M_SCAN;
                    end
                end

                M_SCAN: begin
                    if (rd_valid_i && (words_left_q != 22'd0)) begin
                        s1_valid_q   <= 1'b1;
                        s1_hit_q     <= hit_w;
                        words_left_q <= words_left_q - 22'd1;
                        if ((x_q + {{(COORD_W-3){1'b0}}, 3'd4}) >= w_i) begin
                            x_q <= {COORD_W{1'b0}};
                            y_q <= y_q + {{(COORD_W-1){1'b0}}, 1'b1};
                        end else begin
                            x_q <= x_q + {{(COORD_W-3){1'b0}}, 3'd4};
                        end
                    end else if ((words_left_q == 22'd0) && !s1_valid_q && !rd_busy_i) begin
                        if (axi_err_i) begin
                            err_o   <= 1'b1;
                            busy_o  <= 1'b0;
                            done_o  <= 1'b1;
                            state_q <= M_IDLE;
                        end else if (area_o == {AREA_W{1'b0}}) begin
                            found_o <= 1'b0;
                            busy_o  <= 1'b0;
                            done_o  <= 1'b1;
                            state_q <= M_IDLE;
                        end else begin
                            found_o     <= (area_o >= {{(AREA_W-16){1'b0}}, min_area_i});
                            div_sel_y_q <= 1'b0;
                            div_start_o <= 1'b1;
                            state_q     <= M_DIV_X;
                        end
                    end
                end

                M_DIV_X: begin
                    if (div_done_i) begin
                        cx_o        <= div_quo_i[COORD_W-1:0];
                        div_sel_y_q <= 1'b1;
                        div_start_o <= 1'b1;
                        state_q     <= M_DIV_Y;
                    end
                end

                M_DIV_Y: begin
                    if (div_done_i) begin
                        cy_o    <= div_quo_i[COORD_W-1:0];
                        busy_o  <= 1'b0;
                        done_o  <= 1'b1;
                        state_q <= M_IDLE;
                    end
                end

                default: state_q <= M_IDLE;
            endcase
        end
    end

    // Non-reset datapath accumulators & stage-1 payload
    always @(posedge clk) begin
        if (state_q == M_IDLE && start_i) begin
            sum_x_q          <= {DIV_N_W{1'b0}};
            sum_y_q          <= {DIV_N_W{1'b0}};
            start_word_off_q <= {(2*COORD_W){1'b0}};
        end else begin
            if ((state_q == M_MUL0) && mul_done_i) begin
                words_total_q <= mul_p_ext[21:0];
            end else if ((state_q == M_MUL1) && mul_done_i) begin
                start_word_off_q <= mul_p_i;
            end

            if ((state_q == M_SCAN) && rd_valid_i && (words_left_q != 22'd0)) begin
                s1_x_q   <= x_q;
                s1_y_q   <= y_q;
                s1_min_q <= wmin_w;
                s1_max_q <= wmax_w;
            end

            if (s1_valid_q && s1_any) begin
                sum_x_q <= sum_x_q + {{(DIV_N_W-COORD_W-2){1'b0}}, word_sum_x};
                sum_y_q <= sum_y_q + {{(DIV_N_W-COORD_W-2){1'b0}}, y_mul};
            end
        end
    end

endmodule
