//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_pwr_seq.v
//  Module      : nexa_pwr_seq
//  Description : Multi-domain power switch, isolation clamp, and retention
//                sequencer for ASIC/UPF power domains (e.g. NPU, VISION, CAMs).
//                Power-down: ISO -> RET (if enabled) -> SW off -> wait ACK=0.
//                Power-up:   SW on -> wait ACK=1 -> RET off -> ISO off.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_pwr_seq #(
    parameter NUM_PD          = 4,
    parameter [NUM_PD-1:0] PD_RST_ON = {NUM_PD{1'b1}}
) (
    input  wire              clk,
    input  wire              rst_n,

    input  wire [NUM_PD-1:0] pd_req_i,      // 1 = ON, 0 = OFF
    input  wire [NUM_PD-1:0] pd_ret_en_i,   // 1 = assert retention on power-down
    input  wire [7:0]        seq_dly_i,     // wait cycles per step

    output reg  [NUM_PD-1:0] pwr_sw_o,      // 1 = power switch ON
    output reg  [NUM_PD-1:0] pwr_iso_o,     // 1 = isolation clamps active
    output reg  [NUM_PD-1:0] pwr_ret_o,     // 1 = state retention active
    input  wire [NUM_PD-1:0] pwr_ack_i,     // external power-switch ACK (synced)

    output reg  [NUM_PD-1:0] pd_on_o,       // 1 = domain fully powered & un-isolated
    output wire              busy_o,
    output reg               done_pulse_o
);

    localparam integer PD_IDX_W = (NUM_PD > 1) ? $clog2(NUM_PD) : 1;

    localparam [2:0] P_IDLE   = 3'd0,
                     P_DN_ISO = 3'd1,
                     P_DN_RET = 3'd2,
                     P_DN_SW  = 3'd3,
                     P_UP_SW  = 3'd4,
                     P_UP_RET = 3'd5,
                     P_UP_ISO = 3'd6;

    // 2-FF synchroniser on external pwr_ack_i
    wire [NUM_PD-1:0] ack_sync;
    nexa_cdc_sync #(.WIDTH(NUM_PD), .STAGES(2)) u_ack_sync (
        .clk(clk), .rst_n(rst_n), .d_i(pwr_ack_i), .q_o(ack_sync)
    );

    reg [2:0]          st_q;
    reg [PD_IDX_W-1:0] idx_q;
    reg [7:0]          cnt_q;

    // Find first domain whose current state differs from request
    wire [NUM_PD-1:0] diff_v = pd_req_i ^ pd_on_o;
    reg               has_diff;
    reg [PD_IDX_W-1:0] first_diff;
    integer k;
    always @* begin
        has_diff   = 1'b0;
        first_diff = {PD_IDX_W{1'b0}};
        for (k = NUM_PD - 1; k >= 0; k = k - 1) begin
            if (diff_v[k]) begin
                has_diff   = 1'b1;
                first_diff = k[PD_IDX_W-1:0];
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st_q         <= P_IDLE;
            pwr_sw_o     <= PD_RST_ON;
            pwr_iso_o    <= ~PD_RST_ON;
            pwr_ret_o    <= {NUM_PD{1'b0}};
            pd_on_o      <= PD_RST_ON;
            done_pulse_o <= 1'b0;
        end else begin
            done_pulse_o <= 1'b0;

            case (st_q)
                P_IDLE: begin
                    if (has_diff) begin
                        if (pd_req_i[first_diff]) begin
                            // Power-UP: assert switch first
                            pwr_sw_o[first_diff] <= 1'b1;
                            st_q                 <= P_UP_SW;
                        end else begin
                            // Power-DOWN: isolate outputs first
                            pwr_iso_o[first_diff] <= 1'b1;
                            pd_on_o[first_diff]   <= 1'b0;
                            st_q                  <= P_DN_ISO;
                        end
                    end
                end

                P_DN_ISO: begin
                    if (cnt_q == 8'd0) begin
                        if (pd_ret_en_i[idx_q]) pwr_ret_o[idx_q] <= 1'b1;
                        st_q <= P_DN_RET;
                    end
                end

                P_DN_RET: begin
                    if (cnt_q == 8'd0) begin
                        pwr_sw_o[idx_q] <= 1'b0;
                        st_q            <= P_DN_SW;
                    end
                end

                P_DN_SW: begin
                    if (!ack_sync[idx_q] && (cnt_q == 8'd0)) begin
                        done_pulse_o <= 1'b1;
                        st_q         <= P_IDLE;
                    end
                end

                P_UP_SW: begin
                    if (ack_sync[idx_q] && (cnt_q == 8'd0)) begin
                        pwr_ret_o[idx_q] <= 1'b0;
                        st_q             <= P_UP_RET;
                    end
                end

                P_UP_RET: begin
                    if (cnt_q == 8'd0) begin
                        pwr_iso_o[idx_q] <= 1'b0;
                        st_q             <= P_UP_ISO;
                    end
                end

                P_UP_ISO: begin
                    if (cnt_q == 8'd0) begin
                        pd_on_o[idx_q] <= 1'b1;
                        done_pulse_o   <= 1'b1;
                        st_q           <= P_IDLE;
                    end
                end

                default: st_q <= P_IDLE;
            endcase
        end
    end

    // Non-reset datapath index and wait counter (unconditionally loaded in P_IDLE)
    always @(posedge clk) begin
        case (st_q)
            P_IDLE: if (has_diff) begin
                idx_q <= first_diff;
                cnt_q <= seq_dly_i;
            end
            P_DN_SW: if (!ack_sync[idx_q] && (cnt_q != 8'd0)) cnt_q <= cnt_q - 8'd1;
            P_UP_SW: if ( ack_sync[idx_q] && (cnt_q != 8'd0)) cnt_q <= cnt_q - 8'd1;
            P_DN_ISO, P_DN_RET, P_UP_RET, P_UP_ISO: begin
                if (cnt_q != 8'd0) cnt_q <= cnt_q - 8'd1;
                else               cnt_q <= seq_dly_i;
            end
            default: ;
        endcase
    end

    assign busy_o = (st_q != P_IDLE) || has_diff;

endmodule
