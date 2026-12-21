//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_fusion.v
//  Module      : nexa_fusion
//  Description : Optical-flow + IMU complementary sensor fusion for the UAV
//                flight pipeline (APB slot NEXA_APB_FUSION = 16, 0x4001_0000).
//                Fuses 3-axis gyro, optional accelerometer, optical flow
//                (DX/DY in Q8.4 from Vision Acc), and altitude/ToF range into
//                estimated velocity (vx, vy, vz), position (px, py, pz) and
//                attitude (roll, pitch) with zero CPU intervention per tick.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Datapath    : Serial, ONE shared signed 24x16 multiplier and ONE 40-bit
//                product register across gyro derotation, flow scaling,
//                complementary blend, and position integration (~24 clocks).
//                Pure IEEE 1364-2001 Verilog, ASIC (OpenLane) & FPGA portable.
//  Registers   : APB slave, byte offsets (word aligned, unmapped/RO -> PSLVERR)
//                0x000 CTRL     [0] EN  [1] HW_TRIG (auto-step on gyro_valid_i)
//                               [2] CLR (self-clr: zero vel/pos/att state)
//                               [3] STEP (self-clr: SW trigger fusion update)
//                               [4] FLOW_HOLD (reuse last flow if no new pulse)
//                               [5] IRQ_EN
//                0x004 STATUS   [0] BUSY (RO)  [1] OVR (W1C)  [2] FLOW_SEEN (RO)
//                               [3] ALT_SEEN (RO)  [4] DONE (W1C)
//                0x008 SAMPLES  completed fusion updates (RO)
//                0x00C OVERRUN  dropped triggers while BUSY (RO)
//                0x010 INFO     [7:0] VER=1 [15:8] AXES [16] FLOW_EN [17] ATT_EN
//                0x014 CFG_DT   [7:0] DT_G [15:8] DT_A [23:16] DT_P [31:24] ALPHA_ATT
//                0x018 CFG_FLOW [15:0] K_FLOW (Q8.8) [23:16] K_GYRO [31:24] ALPHA_FLOW
//                0x01C CFG_ALT  [7:0] ALPHA_Z [15:8] ALPHA_VZ [31:16] H_MIN
//                0x020 FLOW_IN  [15:0] DX_Q8_4 [31:16] DY_Q8_4 (write latches flow)
//                0x024 ALT_IN   [15:0] ALT (write latches altitude)
//                0x030+4a GYRO_IN[a]  (a=0..AXES-1, s16)
//                0x040+4a ACC_IN[a]   (a=0..AXES-1, s16)
//                0x050+4a GBIAS[a]    (a=0..AXES-1, s16)
//                0x060+4a AOFF[a]     (a=0..AXES-1, s16)
//                0x100+4a VEL[a]      (RO, s16)
//                0x110+4a POS[a]      (RO, s16)
//                0x120+4k ATT[k]      (RO, k=0 roll, 1 pitch, s16)
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_fusion #(
    parameter AXES    = 3,                   // 2 (XY) or 3 (XY + Z)
    parameter FLOW_EN = 1,                   // 1 = enable optical-flow velocity fusion
    parameter ATT_EN  = 1                    // 1 = enable roll/pitch complementary filter
) (
    input  wire                  clk,
    input  wire                  rst_n,

    // ---------------- APB register slave ----------------
    input  wire                  psel,
    input  wire                  penable,
    input  wire                  pwrite,
    input  wire [11:0]           paddr,
    input  wire [31:0]           pwdata,
    input  wire [3:0]            pstrb,
    output wire [31:0]           prdata,
    output wire                  pready,
    output wire                  pslverr,

    // ---------------- sensor sample inputs (all optional, synchronous) -------
    input  wire                  gyro_valid_i,
    input  wire [AXES*16-1:0]    gyro_data_i, // {z, y, x} s16
    input  wire                  acc_valid_i,
    input  wire [AXES*16-1:0]    acc_data_i,  // {az, ay, ax} s16
    input  wire                  flow_valid_i,
    input  wire [31:0]           flow_data_i, // {dy_q8_4[15:0], dx_q8_4[15:0]}
    input  wire                  alt_valid_i,
    input  wire [15:0]           alt_i,       // height measurement s16

    // ---------------- fused state outputs (registered) -> Position ----------
    output reg                   out_valid_o,
    output wire [AXES*16-1:0]    vel_o,
    output wire [AXES*16-1:0]    pos_o,
    output wire [31:0]           att_o,       // {pitch[15:0], roll[15:0]}
    output wire                  busy_o,
    output wire                  irq_o
);

    localparam integer AX_W     = (AXES > 2) ? 2 : 1;
    localparam integer AX_M1    = AXES - 1;
    localparam integer Z_IDX_I  = (AXES >= 3) ? 2 : 0;
    localparam [AX_W-1:0] AX_ZERO = {AX_W{1'b0}};
    localparam [AX_W-1:0] AX_ONE  = {{(AX_W-1){1'b0}}, 1'b1};
    localparam [AX_W-1:0] AX_LAST = AX_M1[AX_W-1:0];

    localparam [7:0] VERSION = 8'd1;
    localparam [7:0] INFO_AX = AXES[7:0];
    localparam [0:0] HAS_FL  = (FLOW_EN != 0);
    localparam [0:0] HAS_AT  = (ATT_EN  != 0);
    localparam [0:0] HAS_Z   = (AXES    >= 3);

    //==========================================================================
    // APB register front-end
    //==========================================================================
    wire        reg_wr, reg_rd, reg_pwrite;
    wire [11:0] reg_addr;
    wire [31:0] reg_wdata;
    wire [3:0]  reg_wstrb;
    reg  [31:0] reg_rdata;
    reg         reg_err;

    nexa_apb_regif #(.ADDR_W(12), .DATA_W(32)) u_regif (
        .clk(clk), .rst_n(rst_n),
        .psel(psel), .penable(penable), .pwrite(pwrite),
        .paddr(paddr), .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata), .pready(pready), .pslverr(pslverr),
        .reg_wr(reg_wr), .reg_rd(reg_rd), .reg_pwrite(reg_pwrite),
        .reg_addr(reg_addr), .reg_wdata(reg_wdata), .reg_wstrb(reg_wstrb),
        .reg_rdata(reg_rdata), .reg_err(reg_err)
    );

    wire [9:0] widx    = reg_addr[11:2];
    wire       aligned = ~|reg_addr[1:0];

    function [31:0] merge;
        input [31:0] old_v;
        input [31:0] new_v;
        input [3:0]  st;
        begin
            merge = { st[3] ? new_v[31:24] : old_v[31:24],
                      st[2] ? new_v[23:16] : old_v[23:16],
                      st[1] ? new_v[15:8]  : old_v[15:8],
                      st[0] ? new_v[7:0]   : old_v[7:0] };
        end
    endfunction

    function signed [15:0] sat16;
        input signed [23:0] v;
        begin
            if (v > 24'sd32767)       sat16 = 16'sd32767;
            else if (v < -24'sd32768) sat16 = -16'sd32768;
            else                      sat16 = v[15:0];
        end
    endfunction

    function signed [23:0] sat24;
        input signed [31:0] v;
        begin
            if (v > 32'sd8388607)       sat24 = 24'sd8388607;
            else if (v < -32'sd8388608) sat24 = -24'sd8388608;
            else                        sat24 = v[23:0];
        end
    endfunction

    //==========================================================================
    // Registers & state
    //==========================================================================
    reg        en_q, hw_trig_q, flow_hold_q, irq_en_q;
    reg        ovr_q, done_q, flow_seen_q, alt_seen_q;
    reg        flow_pend_q, alt_pend_q, clr_pend_q, sw_step_q;
    reg [15:0] samples_q, overrun_q;

    // Tuning parameters
    reg [7:0]  dt_g_q, dt_a_q, dt_p_q, alpha_att_q;
    reg [15:0] k_flow_q;
    reg [7:0]  k_gyro_q, alpha_flow_q;
    reg [7:0]  alpha_z_q, alpha_vz_q;
    reg [15:0] h_min_q;

    reg signed [15:0] gbias_q [0:AXES-1];
    reg signed [15:0] aoff_q  [0:AXES-1];

    // Persistent fusion states (Q16.8 internal, reset/cleared cleanly)
    reg signed [23:0] vel_q [0:AXES-1];
    reg signed [23:0] pos_q [0:AXES-1];
    reg signed [23:0] att_q [0:1];

    // Registered APB-visible / port outputs
    reg signed [15:0] vel_out_q [0:AXES-1];
    reg signed [15:0] pos_out_q [0:AXES-1];
    reg signed [15:0] att_out_q [0:1];

    // Sensor input staging & persistent state (reset cleanly; X-safe when sensors unused)
    reg signed [15:0] gyro_in_q  [0:AXES-1];
    reg signed [15:0] acc_in_q   [0:AXES-1];
    reg signed [15:0] flow_dx_q, flow_dy_q;
    reg signed [15:0] alt_in_q;

    // Non-reset serial datapath registers (initialized per sample in S_IDLE/FSM)
    reg signed [15:0] gcorr_q    [0:AXES-1];
    reg signed [15:0] acorr_q    [0:AXES-1];
    reg signed [15:0] fx_run_q, fy_run_q;
    reg signed [15:0] alt_run_q;
    reg               flow_use_q, alt_use_q;

    reg signed [23:0] tmp24_q;
    reg signed [15:0] vflow_q;
    reg signed [23:0] acc_v_q;

    // Single shared 24x16 signed multiplier
    reg signed [23:0] mul_a_q;
    reg signed [15:0] mul_b_q;
    reg signed [39:0] prod_q;

    //==========================================================================
    // FSM states (micro-sequenced steps on the shared multiplier)
    //==========================================================================
    localparam [4:0] S_IDLE      = 5'd0,
                     S_ATT_LOAD  = 5'd1,   // att: loop k=0..1 (gyro*dt -> acc blend)
                     S_ATT_MUL1  = 5'd2,
                     S_ATT_ACC1  = 5'd3,
                     S_ATT_MUL2  = 5'd4,
                     S_ATT_ACC2  = 5'd5,
                     S_FL_DER1   = 5'd6,   // flow derotation: k_gyro * gcorr
                     S_FL_DER2   = 5'd7,
                     S_FL_SC1    = 5'd8,   // flow scale 1: derot_flow * k_flow
                     S_FL_SC2    = 5'd9,
                     S_FL_H1     = 5'd10,  // flow scale 2: * h_eff -> vflow
                     S_FL_H2     = 5'd11,
                     S_VEL_LOAD  = 5'd12,  // vel: acc*dt -> flow/alt blend -> pos
                     S_VEL_MUL1  = 5'd13,
                     S_VEL_ACC1  = 5'd14,
                     S_VEL_MUL2  = 5'd15,
                     S_VEL_ACC2  = 5'd16,
                     S_Z_POS1    = 5'd17,  // Z extra pos blend (err_z * alpha_z)
                     S_Z_POS2    = 5'd18,
                     S_POS_MUL   = 5'd19,
                     S_POS_ACC   = 5'd20,
                     S_DONE      = 5'd21;

    reg [4:0]        st_q;
    reg [AX_W-1:0]   ax_q;                 // 0..AXES-1 axis/sub-index
    reg              ph_q;                 // 0=mul reg, 1=prod reg

    assign busy_o = (st_q != S_IDLE);
    assign irq_o  = irq_en_q & (done_q | ovr_q);

    //==========================================================================
    // Bit-sliced APB address decode
    //==========================================================================
    wire [9:0] gyr_off  = widx - 10'd12;   // 0x030..0x038
    wire [9:0] acc_off  = widx - 10'd16;   // 0x040..0x048
    wire [9:0] gbi_off  = widx - 10'd20;   // 0x050..0x058
    wire [9:0] aof_off  = widx - 10'd24;   // 0x060..0x068
    wire [9:0] vel_off  = widx - 10'd64;   // 0x100..0x108
    wire [9:0] pos_off  = widx - 10'd68;   // 0x110..0x118
    wire [9:0] att_off  = widx - 10'd72;   // 0x120..0x124

    wire gyr_ok = aligned && (widx >= 10'd12) && (gyr_off < AXES[9:0]);
    wire acc_ok = aligned && (widx >= 10'd16) && (acc_off < AXES[9:0]);
    wire gbi_ok = aligned && (widx >= 10'd20) && (gbi_off < AXES[9:0]);
    wire aof_ok = aligned && (widx >= 10'd24) && (aof_off < AXES[9:0]);
    wire vel_ok = aligned && (widx >= 10'd64) && (vel_off < AXES[9:0]);
    wire pos_ok = aligned && (widx >= 10'd68) && (pos_off < AXES[9:0]);
    wire att_ok = aligned && (widx >= 10'd72) && (att_off < 10'd2);

    wire [AX_W-1:0] ax_gyr = gyr_off[AX_W-1:0];
    wire [AX_W-1:0] ax_acc = acc_off[AX_W-1:0];
    wire [AX_W-1:0] ax_gbi = gbi_off[AX_W-1:0];
    wire [AX_W-1:0] ax_aof = aof_off[AX_W-1:0];
    wire [AX_W-1:0] ax_vel = vel_off[AX_W-1:0];
    wire [AX_W-1:0] ax_pos = pos_off[AX_W-1:0];
    wire            ax_att = att_off[0];

    // Write merge helpers (read wires outside always @*)
    wire signed [15:0] rd_gyr_w = gyr_ok ? gyro_in_q[ax_gyr] : 16'sd0;
    wire signed [15:0] rd_acc_w = acc_ok ? acc_in_q[ax_acc]  : 16'sd0;
    wire signed [15:0] rd_gbi_w = gbi_ok ? gbias_q[ax_gbi]   : 16'sd0;
    wire signed [15:0] rd_aof_w = aof_ok ? aoff_q[ax_aof]    : 16'sd0;
    wire signed [15:0] rd_vel_w = vel_ok ? vel_out_q[ax_vel] : 16'sd0;
    wire signed [15:0] rd_pos_w = pos_ok ? pos_out_q[ax_pos] : 16'sd0;
    wire signed [15:0] rd_att_w = att_ok ? att_out_q[ax_att] : 16'sd0;

    wire [31:0] wr32_dt   = merge({alpha_att_q, dt_p_q, dt_a_q, dt_g_q}, reg_wdata, reg_wstrb);
    wire [31:0] wr32_flw  = merge({alpha_flow_q, k_gyro_q, k_flow_q},    reg_wdata, reg_wstrb);
    wire [31:0] wr32_altc = merge({h_min_q, alpha_vz_q, alpha_z_q},      reg_wdata, reg_wstrb);
    wire [31:0] wr32_flin = merge({flow_dy_q, flow_dx_q},                reg_wdata, reg_wstrb);
    wire [31:0] wr32_alin = merge({16'd0, alt_in_q},                     reg_wdata, reg_wstrb);
    wire [31:0] wr32_gyr  = merge({{16{rd_gyr_w[15]}}, rd_gyr_w},        reg_wdata, reg_wstrb);
    wire [31:0] wr32_acc  = merge({{16{rd_acc_w[15]}}, rd_acc_w},        reg_wdata, reg_wstrb);
    wire [31:0] wr32_gbi  = merge({{16{rd_gbi_w[15]}}, rd_gbi_w},        reg_wdata, reg_wstrb);
    wire [31:0] wr32_aof  = merge({{16{rd_aof_w[15]}}, rd_aof_w},        reg_wdata, reg_wstrb);

    //==========================================================================
    // Datapath combinational helpers
    //==========================================================================
    wire signed [39:0] prod_shr8  = prod_q >>> 8;
    wire signed [39:0] prod_shr12 = prod_q >>> 12;
    wire signed [39:0] prod_shr16 = prod_q >>> 16;
    wire signed [23:0] cur_vel_w  = vel_q[ax_q];
    wire signed [23:0] cur_pos_w  = pos_q[ax_q];
    wire signed [23:0] cur_att_w  = att_q[ax_q[0]];

    wire signed [23:0] att_pred_w   = sat24({{8{cur_att_w[23]}}, cur_att_w} + prod_shr8[31:0]);
    wire signed [23:0] acc_pred_w   = sat24({{8{cur_vel_w[23]}}, cur_vel_w} + prod_shr8[31:0]);

    wire signed [16:0] acc_proxy_w  = (ax_q == AX_ZERO) ? {acorr_q[1][15], acorr_q[1]}
                                                        : -{acorr_q[0][15], acorr_q[0]};
    wire signed [24:0] acc_proxy24  = $signed({acc_proxy_w, 8'd0});
    wire signed [24:0] att_diff_w   = acc_proxy24 - $signed({att_pred_w[23], att_pred_w});

    // Height clamped to >= H_MIN (unsigned 15-bit positive scale, /256 in FL_H)
    wire signed [15:0] h_eff_s16 = (alt_run_q > $signed({1'b0, h_min_q[14:0]}))
                                 ? alt_run_q : $signed({1'b0, h_min_q[14:0]});

    // Current axis flow/error helpers
    wire signed [15:0] cur_flow_w  = (ax_q == AX_ZERO) ? fx_run_q : fy_run_q;
    wire signed [15:0] cur_gflow_w = (ax_q == AX_ZERO) ? -gcorr_q[1] : gcorr_q[0];

    wire signed [24:0] v_err_fl_w = $signed({vflow_q[15], vflow_q, 8'd0}) - $signed({acc_pred_w[23], acc_pred_w});
    wire signed [24:0] z_err_w    = $signed({alt_run_q[15], alt_run_q, 8'd0}) - $signed({cur_pos_w[23], cur_pos_w});

    wire hw_trig_fire = en_q & hw_trig_q & gyro_valid_i;
    wire start_ev     = (st_q == S_IDLE) && en_q && (sw_step_q || hw_trig_fire);
    wire ovr_ev       = (st_q != S_IDLE) && (sw_step_q || hw_trig_fire);

    wire is_last_ax = (ax_q == AX_LAST);
    wire is_z_ax    = HAS_Z && (ax_q == Z_IDX_I[AX_W-1:0]);

    wire signed [23:0] att_diff_s  = sat24({{7{att_diff_w[24]}}, att_diff_w});
    wire signed [23:0] v_err_fl_s  = sat24({{7{v_err_fl_w[24]}}, v_err_fl_w});
    wire signed [23:0] z_err_s     = sat24({{7{z_err_w[24]}},    z_err_w});

    wire _unused_ok = &{1'b0, reg_rd, wr32_alin[31:16], wr32_gyr[31:16], wr32_acc[31:16],
                        wr32_gbi[31:16], wr32_aof[31:16], prod_shr8[39:32], prod_shr12[39:32],
                        prod_shr16};

    integer i, i_dp;

    //==========================================================================
    // Sequential control, APB writes & persistent state (async reset)
    //==========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            en_q         <= 1'b0;
            hw_trig_q    <= 1'b1;
            flow_hold_q  <= 1'b0;
            irq_en_q     <= 1'b0;
            ovr_q        <= 1'b0;
            done_q       <= 1'b0;
            flow_seen_q  <= 1'b0;
            alt_seen_q   <= 1'b0;
            flow_pend_q  <= 1'b0;
            alt_pend_q   <= 1'b0;
            clr_pend_q   <= 1'b0;
            sw_step_q    <= 1'b0;
            samples_q    <= 16'd0;
            overrun_q    <= 16'd0;
            dt_g_q       <= 8'd16;
            dt_a_q       <= 8'd16;
            dt_p_q       <= 8'd16;
            alpha_att_q  <= 8'd8;
            k_flow_q     <= 16'h0100;
            k_gyro_q     <= 8'd0;
            alpha_flow_q <= 8'd128;
            alpha_z_q    <= 8'd64;
            alpha_vz_q   <= 8'd32;
            h_min_q      <= 16'd256;
            st_q         <= S_IDLE;
            ax_q         <= AX_ZERO;
            ph_q         <= 1'b0;
            out_valid_o  <= 1'b0;
            att_q[0]     <= 24'sd0;
            att_q[1]     <= 24'sd0;
            att_out_q[0] <= 16'sd0;
            att_out_q[1] <= 16'sd0;
            flow_dx_q    <= 16'sd0;
            flow_dy_q    <= 16'sd0;
            alt_in_q     <= 16'sd0;
            for (i = 0; i < AXES; i = i + 1) begin
                gyro_in_q[i] <= 16'sd0;
                acc_in_q[i]  <= 16'sd0;
                gbias_q[i]   <= 16'sd0;
                aoff_q[i]    <= 16'sd0;
                vel_q[i]     <= 24'sd0;
                pos_q[i]     <= 24'sd0;
                vel_out_q[i] <= 16'sd0;
                pos_out_q[i] <= 16'sd0;
            end
        end else begin
            out_valid_o <= 1'b0;
            sw_step_q   <= 1'b0;

            // Latch sensor arrival pulses & capture inputs (hardware or APB)
            if (gyro_valid_i) begin
                for (i = 0; i < AXES; i = i + 1)
                    gyro_in_q[i] <= gyro_data_i[i*16 +: 16];
            end else if (reg_wr && gyr_ok && (st_q == S_IDLE)) begin
                gyro_in_q[ax_gyr] <= wr32_gyr[15:0];
            end

            if (acc_valid_i) begin
                for (i = 0; i < AXES; i = i + 1)
                    acc_in_q[i] <= acc_data_i[i*16 +: 16];
            end else if (reg_wr && acc_ok && (st_q == S_IDLE)) begin
                acc_in_q[ax_acc] <= wr32_acc[15:0];
            end

            if (flow_valid_i) begin
                flow_dx_q   <= flow_data_i[15:0];
                flow_dy_q   <= flow_data_i[31:16];
                flow_pend_q <= 1'b1;
                flow_seen_q <= 1'b1;
            end else if (reg_wr && aligned && (widx == 10'd8)) begin
                flow_dx_q   <= wr32_flin[15:0];
                flow_dy_q   <= wr32_flin[31:16];
                flow_pend_q <= 1'b1;
                flow_seen_q <= 1'b1;
            end

            if (alt_valid_i) begin
                alt_in_q   <= alt_i;
                alt_pend_q <= 1'b1;
                alt_seen_q <= 1'b1;
            end else if (reg_wr && aligned && (widx == 10'd9)) begin
                alt_in_q   <= wr32_alin[15:0];
                alt_pend_q <= 1'b1;
                alt_seen_q <= 1'b1;
            end

            // ---------------- APB writes ----------------
            if (reg_wr && aligned) begin
                if (widx == 10'd0 && reg_wstrb[0]) begin
                    en_q        <= reg_wdata[0];
                    hw_trig_q   <= reg_wdata[1];
                    if (reg_wdata[2]) clr_pend_q <= 1'b1;
                    if (reg_wdata[3]) sw_step_q  <= 1'b1;
                    flow_hold_q <= reg_wdata[4];
                    irq_en_q    <= reg_wdata[5];
                end else if (widx == 10'd1 && reg_wstrb[0]) begin
                    if (reg_wdata[1]) ovr_q  <= 1'b0;
                    if (reg_wdata[4]) done_q <= 1'b0;
                end else if (st_q == S_IDLE) begin
                    if (widx == 10'd5) begin
                        dt_g_q      <= wr32_dt[7:0];
                        dt_a_q      <= wr32_dt[15:8];
                        dt_p_q      <= wr32_dt[23:16];
                        alpha_att_q <= wr32_dt[31:24];
                    end else if (widx == 10'd6) begin
                        k_flow_q     <= wr32_flw[15:0];
                        k_gyro_q     <= wr32_flw[23:16];
                        alpha_flow_q <= wr32_flw[31:24];
                    end else if (widx == 10'd7) begin
                        alpha_z_q  <= wr32_altc[7:0];
                        alpha_vz_q <= wr32_altc[15:8];
                        h_min_q    <= wr32_altc[31:16];
                    end else if (gbi_ok) begin
                        gbias_q[ax_gbi] <= wr32_gbi[15:0];
                    end else if (aof_ok) begin
                        aoff_q[ax_aof]  <= wr32_aof[15:0];
                    end
                end
            end

            // ---------------- Main FSM ----------------
            case (st_q)
                S_IDLE: begin
                    if (!en_q || clr_pend_q) begin
                        clr_pend_q <= 1'b0;
                        att_q[0]   <= 24'sd0;
                        att_q[1]   <= 24'sd0;
                        for (i = 0; i < AXES; i = i + 1) begin
                            vel_q[i] <= 24'sd0;
                            pos_q[i] <= 24'sd0;
                            if (!en_q) begin
                                vel_out_q[i] <= 16'sd0;
                                pos_out_q[i] <= 16'sd0;
                            end
                        end
                        if (!en_q) begin
                            att_out_q[0] <= 16'sd0;
                            att_out_q[1] <= 16'sd0;
                        end
                    end else if (sw_step_q || hw_trig_fire) begin
                        flow_pend_q <= 1'b0;
                        alt_pend_q  <= 1'b0;
                        ax_q        <= AX_ZERO;
                        ph_q        <= 1'b0;
                        if (HAS_AT)      st_q <= S_ATT_LOAD;
                        else if (HAS_FL) st_q <= S_FL_DER1;
                        else             st_q <= S_VEL_LOAD;
                    end
                end

                // ---- Attitude complementary filter (k=0 roll, k=1 pitch) ----
                S_ATT_LOAD: begin
                    ph_q <= 1'b0;
                    st_q <= S_ATT_MUL1;
                end

                S_ATT_MUL1: begin
                    if (!ph_q) ph_q <= 1'b1;
                    else begin ph_q <= 1'b0; st_q <= S_ATT_ACC1; end
                end

                S_ATT_ACC1: st_q <= S_ATT_MUL2;

                S_ATT_MUL2: begin
                    if (!ph_q) ph_q <= 1'b1;
                    else begin ph_q <= 1'b0; st_q <= S_ATT_ACC2; end
                end

                S_ATT_ACC2: begin
                    att_q[ax_q[0]] <= sat24({{8{tmp24_q[23]}}, tmp24_q} + prod_shr8[31:0]);
                    if (ax_q == AX_ONE) begin
                        ax_q <= AX_ZERO;
                        if (HAS_FL) st_q <= S_FL_DER1;
                        else        st_q <= S_VEL_LOAD;
                    end else begin
                        ax_q <= AX_ONE;
                        st_q <= S_ATT_LOAD;
                    end
                end

                // ---- Optical flow branch (ax_q=0 -> X, ax_q=1 -> Y) ----
                S_FL_DER1: begin
                    if (!flow_use_q) begin
                        ax_q <= AX_ZERO;
                        st_q <= S_VEL_LOAD;
                    end else begin
                        if (!ph_q) ph_q <= 1'b1;
                        else begin ph_q <= 1'b0; st_q <= S_FL_DER2; end
                    end
                end

                S_FL_DER2: st_q <= S_FL_SC1;

                S_FL_SC1: begin
                    if (!ph_q) ph_q <= 1'b1;
                    else begin ph_q <= 1'b0; st_q <= S_FL_SC2; end
                end

                S_FL_SC2: st_q <= S_FL_H1;

                S_FL_H1: begin
                    if (!ph_q) ph_q <= 1'b1;
                    else begin ph_q <= 1'b0; st_q <= S_FL_H2; end
                end

                S_FL_H2: st_q <= S_VEL_LOAD;

                // ---- Velocity & Position update (per axis) ----
                S_VEL_LOAD: begin
                    ph_q <= 1'b0;
                    st_q <= S_VEL_MUL1;
                end

                S_VEL_MUL1: begin
                    if (!ph_q) ph_q <= 1'b1;
                    else begin ph_q <= 1'b0; st_q <= S_VEL_ACC1; end
                end

                S_VEL_ACC1: st_q <= S_VEL_MUL2;

                S_VEL_MUL2: begin
                    if (!ph_q) ph_q <= 1'b1;
                    else begin ph_q <= 1'b0; st_q <= S_VEL_ACC2; end
                end

                S_VEL_ACC2: begin
                    if (!is_z_ax) begin
                        vel_q[ax_q] <= flow_use_q
                                     ? sat24({{8{acc_v_q[23]}}, acc_v_q} + prod_shr8[31:0])
                                     : acc_v_q;
                        st_q <= S_POS_MUL;
                    end else begin
                        vel_q[Z_IDX_I] <= alt_use_q
                                        ? sat24({{8{acc_v_q[23]}}, acc_v_q} + prod_shr12[31:0])
                                        : acc_v_q;
                        st_q <= alt_use_q ? S_Z_POS1 : S_POS_MUL;
                    end
                end

                S_Z_POS1: begin
                    if (!ph_q) ph_q <= 1'b1;
                    else begin ph_q <= 1'b0; st_q <= S_Z_POS2; end
                end

                S_Z_POS2: st_q <= S_POS_MUL;

                S_POS_MUL: begin
                    if (!ph_q) ph_q <= 1'b1;
                    else begin ph_q <= 1'b0; st_q <= S_POS_ACC; end
                end

                S_POS_ACC: begin
                    pos_q[ax_q] <= (is_z_ax && alt_use_q)
                                 ? sat24({{8{tmp24_q[23]}}, tmp24_q} + prod_shr8[31:0])
                                 : sat24({{8{cur_pos_w[23]}}, cur_pos_w} + prod_shr8[31:0]);
                    if (is_last_ax) begin
                        st_q <= S_DONE;
                    end else begin
                        ax_q <= ax_q + AX_ONE;
                        st_q <= ((ax_q == AX_ZERO) && HAS_FL && flow_use_q) ? S_FL_DER1 : S_VEL_LOAD;
                    end
                end

                S_DONE: begin
                    for (i = 0; i < AXES; i = i + 1) begin
                        vel_out_q[i] <= sat16(vel_q[i] >>> 8);
                        pos_out_q[i] <= sat16(pos_q[i] >>> 8);
                    end
                    if (HAS_AT) begin
                        att_out_q[0] <= sat16(att_q[0] >>> 8);
                        att_out_q[1] <= sat16(att_q[1] >>> 8);
                    end
                    samples_q   <= samples_q + 16'd1;
                    done_q      <= 1'b1;
                    out_valid_o <= 1'b1;
                    st_q        <= S_IDLE;
                end

                default: st_q <= S_IDLE;
            endcase

            if (ovr_ev) begin
                overrun_q <= overrun_q + 16'd1;
                ovr_q     <= 1'b1;
            end
        end
    end

    //==========================================================================
    // Non-reset datapath (keeps ASIC async-reset tree fanout low)
    //==========================================================================
    always @(posedge clk) begin
        // Shared multiplier product pipe
        prod_q <= mul_a_q * mul_b_q;

        case (st_q)
            S_IDLE: begin
                if (start_ev) begin
                    for (i_dp = 0; i_dp < AXES; i_dp = i_dp + 1) begin
                        gcorr_q[i_dp] <= (gyro_valid_i ? $signed(gyro_data_i[i_dp*16 +: 16]) : gyro_in_q[i_dp]) - gbias_q[i_dp];
                        acorr_q[i_dp] <= (acc_valid_i  ? $signed(acc_data_i[i_dp*16 +: 16])  : acc_in_q[i_dp])  - aoff_q[i_dp];
                    end
                    fx_run_q   <= flow_valid_i ? $signed(flow_data_i[15:0])  : flow_dx_q;
                    fy_run_q   <= flow_valid_i ? $signed(flow_data_i[31:16]) : flow_dy_q;
                    alt_run_q  <= alt_valid_i  ? $signed(alt_i)              : alt_in_q;
                    flow_use_q <= HAS_FL & (flow_pend_q | flow_valid_i | (flow_hold_q & flow_seen_q));
                    alt_use_q  <= HAS_Z  & (alt_pend_q  | alt_valid_i  | alt_seen_q);
                    mul_a_q    <= 24'sd0;
                    mul_b_q    <= 16'sd0;
                    tmp24_q    <= 24'sd0;
                    vflow_q    <= 16'sd0;
                    acc_v_q    <= 24'sd0;
                end
            end

            S_ATT_LOAD: begin
                mul_a_q <= {{8{gcorr_q[ax_q][15]}}, gcorr_q[ax_q]};
                mul_b_q <= {8'd0, dt_g_q};
            end

            S_ATT_ACC1: begin
                tmp24_q <= att_pred_w;
                mul_a_q <= att_diff_s;
                mul_b_q <= {8'd0, alpha_att_q};
            end

            S_FL_DER1: begin
                if (flow_use_q && !ph_q) begin
                    mul_a_q <= {{8{cur_gflow_w[15]}}, cur_gflow_w};
                    mul_b_q <= {8'd0, k_gyro_q};
                end
            end

            S_FL_DER2: begin
                tmp24_q[15:0] <= sat16({{8{cur_flow_w[15]}}, cur_flow_w} + prod_shr8[23:0]);
            end

            S_FL_SC1: begin
                if (!ph_q) begin
                    mul_a_q <= {{8{tmp24_q[15]}}, tmp24_q[15:0]};
                    mul_b_q <= k_flow_q;
                end
            end

            S_FL_SC2: begin
                tmp24_q[15:0] <= sat16(prod_shr8[23:0]);
            end

            S_FL_H1: begin
                if (!ph_q) begin
                    mul_a_q <= {{8{tmp24_q[15]}}, tmp24_q[15:0]};
                    mul_b_q <= h_eff_s16;
                end
            end

            S_FL_H2: begin
                vflow_q <= sat16(prod_shr8[23:0]);
            end

            S_VEL_LOAD: begin
                mul_a_q <= {{8{acorr_q[ax_q][15]}}, acorr_q[ax_q]};
                mul_b_q <= {8'd0, dt_a_q};
            end

            S_VEL_ACC1: begin
                acc_v_q <= acc_pred_w;
                if (!is_z_ax) begin
                    mul_a_q <= v_err_fl_s;
                    mul_b_q <= {8'd0, alpha_flow_q};
                end else begin
                    mul_a_q <= z_err_s;
                    mul_b_q <= {8'd0, alpha_vz_q};
                end
            end

            S_VEL_ACC2: begin
                if (is_z_ax && alt_use_q) begin
                    mul_a_q <= z_err_s;
                    mul_b_q <= {8'd0, alpha_z_q};
                end
            end

            S_Z_POS2: begin
                tmp24_q <= sat24({{8{cur_pos_w[23]}}, cur_pos_w} + prod_shr8[31:0]);
            end

            S_POS_MUL: begin
                if (!ph_q) begin
                    mul_a_q <= cur_vel_w;
                    mul_b_q <= {8'd0, dt_p_q};
                end
            end

            default: ;
        endcase
    end

    //==========================================================================
    // Output packing & APB read mux
    //==========================================================================
    genvar g;
    generate
        for (g = 0; g < AXES; g = g + 1) begin : g_out
            assign vel_o[g*16 +: 16] = vel_out_q[g];
            assign pos_o[g*16 +: 16] = pos_out_q[g];
        end
    endgenerate
    assign att_o = {att_out_q[1], att_out_q[0]};

    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;
        if (!aligned) begin
            reg_err = 1'b1;
        end else if (gyr_ok) begin
            reg_rdata = {{16{rd_gyr_w[15]}}, rd_gyr_w};
        end else if (acc_ok) begin
            reg_rdata = {{16{rd_acc_w[15]}}, rd_acc_w};
        end else if (gbi_ok) begin
            reg_rdata = {{16{rd_gbi_w[15]}}, rd_gbi_w};
        end else if (aof_ok) begin
            reg_rdata = {{16{rd_aof_w[15]}}, rd_aof_w};
        end else if (vel_ok) begin
            reg_rdata = {{16{rd_vel_w[15]}}, rd_vel_w};
            reg_err   = reg_pwrite;
        end else if (pos_ok) begin
            reg_rdata = {{16{rd_pos_w[15]}}, rd_pos_w};
            reg_err   = reg_pwrite;
        end else if (att_ok) begin
            reg_rdata = {{16{rd_att_w[15]}}, rd_att_w};
            reg_err   = reg_pwrite;
        end else begin
            case (widx)
                10'd0: reg_rdata = {26'd0, irq_en_q, flow_hold_q, 1'b0, 1'b0, hw_trig_q, en_q};
                10'd1: reg_rdata = {27'd0, done_q, alt_seen_q, flow_seen_q, ovr_q, busy_o};
                10'd2: begin reg_rdata = {16'd0, samples_q}; reg_err = reg_pwrite; end
                10'd3: begin reg_rdata = {16'd0, overrun_q}; reg_err = reg_pwrite; end
                10'd4: begin reg_rdata = {14'd0, HAS_AT, HAS_FL, INFO_AX, VERSION}; reg_err = reg_pwrite; end
                10'd5: reg_rdata = {alpha_att_q, dt_p_q, dt_a_q, dt_g_q};
                10'd6: reg_rdata = {alpha_flow_q, k_gyro_q, k_flow_q};
                10'd7: reg_rdata = {h_min_q, alpha_vz_q, alpha_z_q};
                10'd8: reg_rdata = {flow_dy_q, flow_dx_q};
                10'd9: reg_rdata = {{16{alt_in_q[15]}}, alt_in_q};
                default: reg_err = 1'b1;
            endcase
        end
    end

endmodule
