//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_position.v
//  Module      : nexa_position
//  Description : Outer-loop UAV position, velocity, altitude & attitude
//                setpoint controller (APB slot NEXA_APB_POSITION = 17, 0x4001_1000).
//                Consumes fused state (vel, pos, att) from nexa_fusion, RC sticks
//                from nexa_rc, and hardware safety action from nexa_apb_failsafe,
//                driving body-rate setpoints -> nexa_pid.sp_ext_i and throttle
//                -> nexa_mixer.thr_ext_i.
//                Modes (after failsafe override):
//                  0 = MANUAL   : RC sticks -> tilt/rate & direct throttle
//                  1 = ALT_HOLD : XY from RC, Z closed-loop PD -> throttle
//                  2 = POS_HOLD : XY pos->vel->tilt + Z ALT_HOLD + Attitude P
//                  3 = LAND     : XY velocity brake (0) + controlled -LAND_VZ
//                                 descent + flare/cut below H_LAND
//                Failsafe override (when FS_OVR_EN=1):
//                  fs_action_i=1 (HOLD) -> auto-latch current pos & force POS_HOLD
//                  fs_action_i=2 (LAND) -> force LAND mode
//                  fs_action_i=3 (KILL) -> immediate rate_sp_o=0, thr_o=0
//  Datapath    : Serial, ONE shared signed 17x16 multiplier and ONE 33-bit
//                product register, pure IEEE 1364-2001 Verilog, ASIC & FPGA portable.
//  Registers   : APB slave, byte offsets (word aligned, unmapped/RO -> PSLVERR)
//                0x000 CTRL       [0] EN [1] HW_TRIG [3:2] MODE [4] FS_OVR_EN
//                                 [5] CLR [6] STEP [7] LATCH_SP [8] IRQ_EN
//                0x004 STATUS     [0] BUSY [1] OVR(W1C) [2] DONE(W1C)
//                                 [4:3] MODE_EFF [6:5] FS_ACT [7] LANDED [8] KILLED
//                0x008 SAMPLES    RO completed ticks
//                0x00C OVERRUN    RO dropped triggers while BUSY
//                0x010 INFO       [7:0] VER=1 [15:8] AXES [16] HAS_Z [17] HAS_ATT [23:18] RC_NCH
//                0x014 CFG_LIM    [15:0] TILT_MAX [31:16] RATE_MAX
//                0x018 CFG_THR    [15:0] THR_HOVER [31:16] THR_MAX
//                0x01C CFG_LAND   [15:0] LAND_VZ [31:16] H_LAND
//                0x020 CFG_RCMAP  [2:0] CH_R [6:4] CH_P [10:8] CH_T [14:12] CH_Y [31:16] RC_MID
//                0x024 CFG_RCSC   [7:0] SCALE_XY [15:8] SCALE_YAW [23:16] DEADBAND
//                0x028 CFG_KP_XY  [15:0] KP_POS_XY [31:16] KP_VEL_XY (Q8.8 signed)
//                0x02C CFG_KP_Z   [15:0] KP_POS_Z  [31:16] KP_VEL_Z  (Q8.8 signed)
//                0x030 CFG_Z_EXT  [15:0] KD_VZ     [31:16] VEL_MAX
//                0x034 CFG_KP_ATT [15:0] KP_ROLL   [31:16] KP_PITCH  (Q8.8 signed)
//                0x040+4a POS_SP[a]   (a=0..AXES-1, s16)
//                0x050+4a POS_IN[a]   (a=0..AXES-1, s16)
//                0x060+4a VEL_IN[a]   (a=0..AXES-1, s16)
//                0x070+4k ATT_IN[k]   (k=0 roll, 1 pitch, s16)
//                0x080+4j RC_CH[j]    (j=0 R, 1 P, 2 T, 3 Y, u16)
//                0x100+4a RATE_SP[a]  (a=0..2 roll/pitch/yaw, RO s16)
//                0x110    THR_OUT     (RO u16)
//                0x114    DBG_VSP     (RO {vy_sp[15:0], vx_sp[15:0]})
//                0x118    DBG_ATTSP   (RO {pitch_sp[15:0], roll_sp[15:0]})
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_position #(
    parameter AXES         = 3,              // 2 (XY) or 3 (XY + Z)
    parameter RC_NCH       = 8,              // RC channels packed in rc_data_i
    parameter RC_CHW       = 12,             // RC channel width (12 matches nexa_rc)
    parameter HAS_Z_HOLD   = 1,              // 1 = enable altitude hold & LAND loop
    parameter HAS_ATT_LOOP = 1               // 1 = enable roll/pitch angle->rate P loop
) (
    input  wire                       clk,
    input  wire                       rst_n,

    // ---------------- APB register slave ----------------
    input  wire                       psel,
    input  wire                       penable,
    input  wire                       pwrite,
    input  wire [11:0]                paddr,
    input  wire [31:0]                pwdata,
    input  wire [3:0]                 pstrb,
    output wire [31:0]                prdata,
    output wire                       pready,
    output wire                       pslverr,

    // ---------------- Fused state inputs (from nexa_fusion) ----------------
    input  wire                       state_valid_i,
    input  wire [AXES*16-1:0]         vel_i,
    input  wire [AXES*16-1:0]         pos_i,
    input  wire [31:0]                att_i,       // {pitch[15:0], roll[15:0]}

    // ---------------- RC & Failsafe inputs ----------------
    input  wire                       rc_valid_i,
    input  wire [RC_NCH*RC_CHW-1:0]   rc_data_i,
    input  wire [1:0]                 fs_action_i, // 0=NONE, 1=HOLD, 2=LAND, 3=KILL

    // ---------------- Setpoint outputs -> PID & Mixer ----------------
    output reg                        out_valid_o,
    output wire [47:0]                rate_sp_o,   // {yaw[15:0], pitch[15:0], roll[15:0]}
    output reg  [15:0]                thr_o,
    output wire [1:0]                 mode_eff_o,
    output wire                       busy_o,
    output wire                       irq_o
);

    localparam integer AX_W     = (AXES > 2) ? 2 : 1;
    localparam integer Z_IDX_I  = (AXES >= 3) ? 2 : 0;
    localparam [7:0]   VERSION  = 8'd1;
    localparam [7:0]   INFO_AX  = AXES[7:0];
    localparam [5:0]   INFO_RCN = RC_NCH[5:0];
    localparam [0:0]   HAS_Z    = (AXES >= 3) && (HAS_Z_HOLD != 0);
    localparam [0:0]   HAS_ATT  = (HAS_ATT_LOOP != 0);

    localparam [1:0]   M_MANUAL   = 2'd0,
                       M_ALT_HOLD = 2'd1,
                       M_POS_HOLD = 2'd2,
                       M_LAND     = 2'd3;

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

    // Clamp 25-bit signed Q(value) into signed 16-bit [-lim, +lim]
    function signed [15:0] sat_sym16;
        input signed [24:0] v;
        input        [15:0] lim;
        reg signed [24:0] lim_pos;
        reg signed [24:0] lim_neg;
        begin
            lim_pos = lim[15] ? 25'sd32767 : $signed({9'd0, lim});
            lim_neg = -lim_pos;
            if (v > lim_pos)      sat_sym16 = lim_pos[15:0];
            else if (v < lim_neg) sat_sym16 = lim_neg[15:0];
            else                  sat_sym16 = v[15:0];
        end
    endfunction

    // Clamp 25-bit signed value into unsigned [0, lim]
    function [15:0] clamp_u16;
        input signed [24:0] v;
        input        [15:0] lim;
        reg signed [24:0] lim_pos;
        begin
            lim_pos = $signed({9'd0, lim});
            if (v <= 25'sd0)       clamp_u16 = 16'd0;
            else if (v >= lim_pos) clamp_u16 = lim;
            else                   clamp_u16 = v[15:0];
        end
    endfunction

    // Deadband helper on centered 17-bit stick delta
    function signed [16:0] apply_db;
        input        [15:0] ch_val;
        input        [15:0] mid;
        input        [7:0]  db;
        reg signed [16:0] d;
        reg signed [16:0] db_s;
        begin
            d    = $signed({1'b0, ch_val}) - $signed({1'b0, mid});
            db_s = $signed({9'd0, db});
            if (d > db_s)       apply_db = d - db_s;
            else if (d < -db_s) apply_db = d + db_s;
            else                apply_db = 17'sd0;
        end
    endfunction

    //==========================================================================
    // Registers & persistent state (async reset)
    //==========================================================================
    reg        en_q, hw_trig_q, fs_ovr_en_q, irq_en_q;
    reg [1:0]  mode_q;
    reg        ovr_q, done_q, landed_q, clr_pend_q, sw_step_q, fs_hold_lat_q;
    reg [15:0] samples_q, overrun_q;

    // Limits & throttle
    reg [15:0] tilt_max_q, rate_max_q;
    reg [15:0] thr_hover_q, thr_max_q;
    reg [15:0] land_vz_q;
    reg signed [15:0] h_land_q;

    // RC mapping & scale
    reg [2:0]  ch_r_q, ch_p_q, ch_t_q, ch_y_q;
    reg [15:0] rc_mid_q;
    reg [7:0]  rc_scale_xy_q, rc_scale_yaw_q, rc_db_q;

    // Gains (Q8.8 signed)
    reg signed [15:0] kp_pos_xy_q, kp_vel_xy_q;
    reg signed [15:0] kp_pos_z_q,  kp_vel_z_q;
    reg signed [15:0] kd_vz_q;
    reg        [15:0] vel_max_q;
    reg signed [15:0] kp_roll_q, kp_pitch_q;

    // Setpoint & sensor inputs
    reg signed [15:0] pos_sp_q  [0:AXES-1];
    reg signed [15:0] pos_in_q  [0:AXES-1];
    reg signed [15:0] vel_in_q  [0:AXES-1];
    reg signed [15:0] att_in_q  [0:1];
    reg        [15:0] rc_ch_q   [0:3];     // 0=R, 1=P, 2=T, 3=Y

    reg signed [15:0] prev_vz_q;
    reg signed [15:0] rate_sp_q [0:2];

    // Non-reset serial datapath registers (initialized in S_IDLE/FSM)
    reg signed [15:0] pos_run_q [0:AXES-1];
    reg signed [15:0] vel_run_q [0:AXES-1];
    reg signed [15:0] att_run_q [0:1];
    reg signed [16:0] rc_db_q_r [0:2];     // 0=R, 1=P, 2=Y centered+deadband
    reg        [15:0] thr_rc_run_q;
    reg        [1:0]  mode_run_q;
    reg               kill_run_q;

    reg signed [15:0] vx_sp_q, vy_sp_q, vz_sp_q;
    reg signed [15:0] roll_sp_q, pitch_sp_q, yaw_sp_q;
    reg signed [15:0] rate_tmp_q [0:1];
    reg signed [24:0] tmp25_q;
    reg        [15:0] thr_pd_q;

    // Shared signed 17x16 multiplier
    reg signed [16:0] mul_a_q;
    reg signed [15:0] mul_b_q;
    reg signed [32:0] prod_q;

    //==========================================================================
    // FSM states (clean ph=0 load mul -> ph=1 latch prod -> capture/next)
    //==========================================================================
    localparam [4:0] S_IDLE     = 5'd0,
                     S_RC_R     = 5'd1,
                     S_RC_P     = 5'd2,
                     S_RC_Y     = 5'd3,
                     S_XY_DEC   = 5'd4,
                     S_POS_X    = 5'd5,
                     S_POS_Y    = 5'd6,
                     S_VEL_PREP = 5'd7,
                     S_VEL_X    = 5'd8,
                     S_VEL_Y    = 5'd9,
                     S_ATT_CAP  = 5'd10,
                     S_ATT_R    = 5'd11,
                     S_ATT_P    = 5'd12,
                     S_ATT_END  = 5'd13,
                     S_Z_POS    = 5'd14,
                     S_Z_VCAP   = 5'd15,
                     S_Z_VEL    = 5'd16,
                     S_Z_D      = 5'd17,
                     S_Z_END    = 5'd18,
                     S_DONE     = 5'd19;

    reg [4:0] st_q;
    reg       ph_q;

    //==========================================================================
    // Failsafe / effective mode decode & APB bit-sliced address decode
    //==========================================================================
    wire [1:0] fs_act_eff  = fs_ovr_en_q ? fs_action_i : 2'd0;
    wire       fs_kill_w   = (fs_act_eff == 2'd3);
    wire       fs_hold_w   = (fs_act_eff == 2'd1);
    wire [1:0] mode_eff_w  = (fs_act_eff == 2'd1) ? M_POS_HOLD :
                             (fs_act_eff == 2'd2) ? M_LAND     : mode_q;

    assign mode_eff_o = mode_eff_w;
    assign busy_o     = (st_q != S_IDLE);
    assign irq_o      = irq_en_q & (done_q | ovr_q);

    wire [9:0] psp_off = widx - 10'd16;    // 0x040..0x048
    wire [9:0] pin_off = widx - 10'd20;    // 0x050..0x058
    wire [9:0] vin_off = widx - 10'd24;    // 0x060..0x068
    wire [9:0] ain_off = widx - 10'd28;    // 0x070..0x074
    wire [9:0] rcn_off = widx - 10'd32;    // 0x080..0x08C
    wire [9:0] rsp_off = widx - 10'd64;    // 0x100..0x108

    wire psp_ok = aligned && (widx >= 10'd16) && (psp_off < AXES[9:0]);
    wire pin_ok = aligned && (widx >= 10'd20) && (pin_off < AXES[9:0]);
    wire vin_ok = aligned && (widx >= 10'd24) && (vin_off < AXES[9:0]);
    wire ain_ok = aligned && (widx >= 10'd28) && (ain_off < 10'd2);
    wire rcn_ok = aligned && (widx >= 10'd32) && (rcn_off < 10'd4);
    wire rsp_ok = aligned && (widx >= 10'd64) && (rsp_off < 10'd3);

    wire [AX_W-1:0] ax_psp = psp_off[AX_W-1:0];
    wire [AX_W-1:0] ax_pin = pin_off[AX_W-1:0];
    wire [AX_W-1:0] ax_vin = vin_off[AX_W-1:0];
    wire            ax_ain = ain_off[0];
    wire [1:0]      ax_rcn = rcn_off[1:0];
    wire [1:0]      ax_rsp = rsp_off[1:0];

    wire signed [15:0] rd_psp_w = psp_ok ? pos_sp_q[ax_psp] : 16'sd0;
    wire signed [15:0] rd_pin_w = pin_ok ? pos_in_q[ax_pin] : 16'sd0;
    wire signed [15:0] rd_vin_w = vin_ok ? vel_in_q[ax_vin] : 16'sd0;
    wire signed [15:0] rd_ain_w = ain_ok ? att_in_q[ax_ain] : 16'sd0;
    wire        [15:0] rd_rcn_w = rcn_ok ? rc_ch_q[ax_rcn]  : 16'd0;
    wire signed [15:0] rd_rsp_w = (rsp_ok && (ax_rsp < 2'd3)) ? rate_sp_q[ax_rsp] : 16'sd0;

    wire [31:0] wr32_lim   = merge({rate_max_q, tilt_max_q},                      reg_wdata, reg_wstrb);
    wire [31:0] wr32_thr   = merge({thr_max_q, thr_hover_q},                      reg_wdata, reg_wstrb);
    wire [31:0] wr32_land  = merge({h_land_q, land_vz_q},                         reg_wdata, reg_wstrb);
    wire [31:0] wr32_rcm   = merge({rc_mid_q, 1'b0, ch_y_q, 1'b0, ch_t_q, 1'b0, ch_p_q, 1'b0, ch_r_q}, reg_wdata, reg_wstrb);
    wire [31:0] wr32_rcs   = merge({8'd0, rc_db_q, rc_scale_yaw_q, rc_scale_xy_q}, reg_wdata, reg_wstrb);
    wire [31:0] wr32_kpxy  = merge({kp_vel_xy_q, kp_pos_xy_q},                    reg_wdata, reg_wstrb);
    wire [31:0] wr32_kpz   = merge({kp_vel_z_q, kp_pos_z_q},                      reg_wdata, reg_wstrb);
    wire [31:0] wr32_zext  = merge({vel_max_q, kd_vz_q},                          reg_wdata, reg_wstrb);
    wire [31:0] wr32_kpatt = merge({kp_pitch_q, kp_roll_q},                       reg_wdata, reg_wstrb);
    wire [31:0] wr32_psp   = merge({{16{rd_psp_w[15]}}, rd_psp_w},                reg_wdata, reg_wstrb);
    wire [31:0] wr32_pin   = merge({{16{rd_pin_w[15]}}, rd_pin_w},                reg_wdata, reg_wstrb);
    wire [31:0] wr32_vin   = merge({{16{rd_vin_w[15]}}, rd_vin_w},                reg_wdata, reg_wstrb);
    wire [31:0] wr32_ain   = merge({{16{rd_ain_w[15]}}, rd_ain_w},                reg_wdata, reg_wstrb);
    wire [31:0] wr32_rcn   = merge({16'd0, rd_rcn_w},                             reg_wdata, reg_wstrb);

    // RC channel slicer from packed rc_data_i (12-bit channels zero-extended to u16)
    function [15:0] rc_extract;
        input [RC_NCH*RC_CHW-1:0] vec;
        input [2:0]               idx;
        integer k;
        reg [RC_CHW-1:0] ch_tmp;
        begin
            ch_tmp = {RC_CHW{1'b0}};
            for (k = 0; k < RC_NCH; k = k + 1) begin
                if (idx == k[2:0])
                    ch_tmp = vec[k*RC_CHW +: RC_CHW];
            end
            rc_extract = {{(16-RC_CHW){1'b0}}, ch_tmp};
        end
    endfunction

    //==========================================================================
    // Datapath combinational helpers
    //==========================================================================
    wire signed [32:0] prod_shr8 = prod_q >>> 8;
    wire signed [24:0] prod25    = prod_shr8[24:0];

    wire signed [16:0] err_px_w  = $signed({pos_sp_q[0][15], pos_sp_q[0]}) - $signed({pos_run_q[0][15], pos_run_q[0]});
    wire signed [16:0] err_py_w  = $signed({pos_sp_q[1][15], pos_sp_q[1]}) - $signed({pos_run_q[1][15], pos_run_q[1]});
    wire signed [16:0] err_vx_w  = $signed({vx_sp_q[15], vx_sp_q})         - $signed({vel_run_q[0][15], vel_run_q[0]});
    wire signed [16:0] err_vy_w  = $signed({vy_sp_q[15], vy_sp_q})         - $signed({vel_run_q[1][15], vel_run_q[1]});
    wire signed [16:0] err_ar_w  = $signed({roll_sp_q[15], roll_sp_q})     - $signed({att_run_q[0][15], att_run_q[0]});
    wire signed [16:0] err_ap_w  = $signed({pitch_sp_q[15], pitch_sp_q})   - $signed({att_run_q[1][15], att_run_q[1]});
    wire signed [16:0] err_pz_w  = $signed({pos_sp_q[Z_IDX_I][15], pos_sp_q[Z_IDX_I]})
                                 - $signed({pos_run_q[Z_IDX_I][15], pos_run_q[Z_IDX_I]});
    wire signed [16:0] err_vz_w  = $signed({vz_sp_q[15], vz_sp_q})         - $signed({vel_run_q[Z_IDX_I][15], vel_run_q[Z_IDX_I]});
    wire signed [16:0] dvz_w     = $signed({vel_run_q[Z_IDX_I][15], vel_run_q[Z_IDX_I]})
                                 - $signed({prev_vz_q[15], prev_vz_q});

    wire        [15:0] thr_pd_w  = clamp_u16($signed({9'd0, thr_hover_q}) + tmp25_q - prod25, thr_max_q);
    wire               landed_ev = HAS_Z && (mode_run_q == M_LAND) && (pos_run_q[Z_IDX_I] <= h_land_q);

    wire hw_trig_fire = en_q & hw_trig_q & state_valid_i;
    wire start_ev     = (st_q == S_IDLE) && en_q && (sw_step_q || hw_trig_fire);
    wire ovr_ev       = (st_q != S_IDLE) && (sw_step_q || hw_trig_fire);

    wire _unused_ok = &{1'b0, reg_rd, wr32_rcm[15], wr32_rcm[11], wr32_rcm[7], wr32_rcm[3],
                        wr32_rcs[31:24], wr32_psp[31:16], wr32_pin[31:16],
                        wr32_vin[31:16], wr32_ain[31:16], wr32_rcn[31:16], prod_shr8[32:25]};

    integer i, i_dp;

    //==========================================================================
    // Sequential control, APB writes & persistent state (async reset)
    //==========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            en_q           <= 1'b0;
            hw_trig_q      <= 1'b1;
            mode_q         <= M_MANUAL;
            fs_ovr_en_q    <= 1'b1;
            irq_en_q       <= 1'b0;
            ovr_q          <= 1'b0;
            done_q         <= 1'b0;
            landed_q       <= 1'b0;
            clr_pend_q     <= 1'b0;
            sw_step_q      <= 1'b0;
            fs_hold_lat_q  <= 1'b0;
            samples_q      <= 16'd0;
            overrun_q      <= 16'd0;

            tilt_max_q     <= 16'd512;
            rate_max_q     <= 16'd2000;
            thr_hover_q    <= 16'd1000;
            thr_max_q      <= 16'd2047;
            land_vz_q      <= 16'd100;
            h_land_q       <= 16'sd50;

            ch_r_q         <= 3'd0;
            ch_p_q         <= 3'd1;
            ch_t_q         <= 3'd2;
            ch_y_q         <= 3'd3;
            rc_mid_q       <= 16'd1024;
            rc_scale_xy_q  <= 8'd64;
            rc_scale_yaw_q <= 8'd128;
            rc_db_q        <= 8'd8;

            kp_pos_xy_q    <= 16'sd128;
            kp_vel_xy_q    <= 16'sd128;
            kp_pos_z_q     <= 16'sd128;
            kp_vel_z_q     <= 16'sd256;
            kd_vz_q        <= 16'sd32;
            vel_max_q      <= 16'd512;
            kp_roll_q      <= 16'sd256;
            kp_pitch_q     <= 16'sd256;

            for (i = 0; i < AXES; i = i + 1) begin
                pos_sp_q[i] <= 16'sd0;
                pos_in_q[i] <= 16'sd0;
                vel_in_q[i] <= 16'sd0;
            end
            att_in_q[0]    <= 16'sd0;
            att_in_q[1]    <= 16'sd0;
            rc_ch_q[0]     <= 16'd1024;
            rc_ch_q[1]     <= 16'd1024;
            rc_ch_q[2]     <= 16'd0;
            rc_ch_q[3]     <= 16'd1024;

            prev_vz_q      <= 16'sd0;
            rate_sp_q[0]   <= 16'sd0;
            rate_sp_q[1]   <= 16'sd0;
            rate_sp_q[2]   <= 16'sd0;
            thr_o          <= 16'd0;
            out_valid_o    <= 1'b0;

            st_q           <= S_IDLE;
            ph_q           <= 1'b0;
        end else begin
            out_valid_o <= 1'b0;
            sw_step_q   <= 1'b0;

            // Capture incoming fused state & RC samples
            if (state_valid_i) begin
                for (i = 0; i < AXES; i = i + 1) begin
                    pos_in_q[i] <= pos_i[i*16 +: 16];
                    vel_in_q[i] <= vel_i[i*16 +: 16];
                end
                att_in_q[0] <= att_i[15:0];
                att_in_q[1] <= att_i[31:16];
            end else if (reg_wr && (st_q == S_IDLE)) begin
                if (pin_ok) pos_in_q[ax_pin] <= wr32_pin[15:0];
                if (vin_ok) vel_in_q[ax_vin] <= wr32_vin[15:0];
                if (ain_ok) att_in_q[ax_ain] <= wr32_ain[15:0];
            end

            if (rc_valid_i) begin
                rc_ch_q[0] <= rc_extract(rc_data_i, ch_r_q);
                rc_ch_q[1] <= rc_extract(rc_data_i, ch_p_q);
                rc_ch_q[2] <= rc_extract(rc_data_i, ch_t_q);
                rc_ch_q[3] <= rc_extract(rc_data_i, ch_y_q);
            end else if (reg_wr && rcn_ok && (st_q == S_IDLE)) begin
                rc_ch_q[ax_rcn] <= wr32_rcn[15:0];
            end

            // Track failsafe HOLD rising edge -> auto-latch current position
            if (!fs_hold_w) begin
                fs_hold_lat_q <= 1'b0;
            end else if (!fs_hold_lat_q) begin
                fs_hold_lat_q <= 1'b1;
                for (i = 0; i < AXES; i = i + 1)
                    pos_sp_q[i] <= state_valid_i ? $signed(pos_i[i*16 +: 16]) : pos_in_q[i];
            end

            // ---------------- APB writes ----------------
            if (reg_wr && aligned) begin
                if (widx == 10'd0) begin
                    if (reg_wstrb[0]) begin
                        en_q        <= reg_wdata[0];
                        hw_trig_q   <= reg_wdata[1];
                        mode_q      <= reg_wdata[3:2];
                        fs_ovr_en_q <= reg_wdata[4];
                        if (reg_wdata[5]) clr_pend_q <= 1'b1;
                        if (reg_wdata[6]) sw_step_q  <= 1'b1;
                        if (reg_wdata[7]) begin
                            for (i = 0; i < AXES; i = i + 1)
                                pos_sp_q[i] <= pos_in_q[i];
                        end
                    end
                    if (reg_wstrb[1]) begin
                        irq_en_q <= reg_wdata[8];
                    end
                end else if (widx == 10'd1 && reg_wstrb[0]) begin
                    if (reg_wdata[1]) ovr_q  <= 1'b0;
                    if (reg_wdata[2]) done_q <= 1'b0;
                end else if (st_q == S_IDLE) begin
                    if (widx == 10'd5) begin
                        tilt_max_q <= wr32_lim[15:0];
                        rate_max_q <= wr32_lim[31:16];
                    end else if (widx == 10'd6) begin
                        thr_hover_q <= wr32_thr[15:0];
                        thr_max_q   <= wr32_thr[31:16];
                    end else if (widx == 10'd7) begin
                        land_vz_q <= wr32_land[15:0];
                        h_land_q  <= wr32_land[31:16];
                    end else if (widx == 10'd8) begin
                        ch_r_q   <= wr32_rcm[2:0];
                        ch_p_q   <= wr32_rcm[6:4];
                        ch_t_q   <= wr32_rcm[10:8];
                        ch_y_q   <= wr32_rcm[14:12];
                        rc_mid_q <= wr32_rcm[31:16];
                    end else if (widx == 10'd9) begin
                        rc_scale_xy_q  <= wr32_rcs[7:0];
                        rc_scale_yaw_q <= wr32_rcs[15:8];
                        rc_db_q        <= wr32_rcs[23:16];
                    end else if (widx == 10'd10) begin
                        kp_pos_xy_q <= wr32_kpxy[15:0];
                        kp_vel_xy_q <= wr32_kpxy[31:16];
                    end else if (widx == 10'd11) begin
                        kp_pos_z_q <= wr32_kpz[15:0];
                        kp_vel_z_q <= wr32_kpz[31:16];
                    end else if (widx == 10'd12) begin
                        kd_vz_q   <= wr32_zext[15:0];
                        vel_max_q <= wr32_zext[31:16];
                    end else if (widx == 10'd13) begin
                        kp_roll_q  <= wr32_kpatt[15:0];
                        kp_pitch_q <= wr32_kpatt[31:16];
                    end else if (psp_ok) begin
                        pos_sp_q[ax_psp] <= wr32_psp[15:0];
                    end
                end
            end

            // Immediate hardware KILL safety output zeroing while idle
            if (!en_q || fs_kill_w) begin
                if (st_q == S_IDLE) begin
                    rate_sp_q[0] <= 16'sd0;
                    rate_sp_q[1] <= 16'sd0;
                    rate_sp_q[2] <= 16'sd0;
                    thr_o        <= 16'd0;
                end
            end

            // ---------------- Main FSM ----------------
            case (st_q)
                S_IDLE: begin
                    if (!en_q || clr_pend_q) begin
                        clr_pend_q   <= 1'b0;
                        landed_q     <= 1'b0;
                        prev_vz_q    <= 16'sd0;
                        rate_sp_q[0] <= 16'sd0;
                        rate_sp_q[1] <= 16'sd0;
                        rate_sp_q[2] <= 16'sd0;
                        thr_o        <= 16'd0;
                    end else if (sw_step_q || hw_trig_fire) begin
                        ph_q <= 1'b0;
                        if (fs_kill_w) st_q <= S_DONE;
                        else           st_q <= S_RC_R;
                    end
                end

                S_RC_R: begin
                    if (!ph_q) ph_q <= 1'b1;
                    else begin ph_q <= 1'b0; st_q <= S_RC_P; end
                end

                S_RC_P: begin
                    if (!ph_q) ph_q <= 1'b1;
                    else begin ph_q <= 1'b0; st_q <= S_RC_Y; end
                end

                S_RC_Y: begin
                    if (!ph_q) ph_q <= 1'b1;
                    else begin ph_q <= 1'b0; st_q <= S_XY_DEC; end
                end

                S_XY_DEC: begin
                    ph_q <= 1'b0;
                    if (mode_run_q == M_POS_HOLD)
                        st_q <= S_POS_X;
                    else if (mode_run_q == M_LAND)
                        st_q <= S_VEL_X;
                    else if (HAS_ATT)
                        st_q <= S_ATT_R;
                    else if (HAS_Z && (mode_run_q == M_ALT_HOLD))
                        st_q <= S_Z_POS;
                    else
                        st_q <= S_DONE;
                end

                S_POS_X: begin
                    if (!ph_q) ph_q <= 1'b1;
                    else begin ph_q <= 1'b0; st_q <= S_POS_Y; end
                end

                S_POS_Y: begin
                    if (!ph_q) ph_q <= 1'b1;
                    else begin ph_q <= 1'b0; st_q <= S_VEL_PREP; end
                end

                S_VEL_PREP: begin
                    ph_q <= 1'b0;
                    st_q <= S_VEL_X;
                end

                S_VEL_X: begin
                    if (!ph_q) ph_q <= 1'b1;
                    else begin ph_q <= 1'b0; st_q <= S_VEL_Y; end
                end

                S_VEL_Y: begin
                    if (!ph_q) ph_q <= 1'b1;
                    else begin ph_q <= 1'b0; st_q <= S_ATT_CAP; end
                end

                S_ATT_CAP: begin
                    ph_q <= 1'b0;
                    if (HAS_ATT)                              st_q <= S_ATT_R;
                    else if (HAS_Z && mode_run_q != M_MANUAL) st_q <= S_Z_POS;
                    else                                      st_q <= S_DONE;
                end

                S_ATT_R: begin
                    if (!ph_q) ph_q <= 1'b1;
                    else begin ph_q <= 1'b0; st_q <= S_ATT_P; end
                end

                S_ATT_P: begin
                    if (!ph_q) ph_q <= 1'b1;
                    else begin ph_q <= 1'b0; st_q <= S_ATT_END; end
                end

                S_ATT_END: begin
                    ph_q <= 1'b0;
                    if (HAS_Z && (mode_run_q != M_MANUAL)) st_q <= S_Z_POS;
                    else                                   st_q <= S_DONE;
                end

                S_Z_POS: begin
                    if (mode_run_q == M_LAND) begin
                        ph_q <= 1'b0;
                        st_q <= S_Z_VEL;
                    end else begin
                        if (!ph_q) ph_q <= 1'b1;
                        else begin ph_q <= 1'b0; st_q <= S_Z_VCAP; end
                    end
                end

                S_Z_VCAP: begin
                    ph_q <= 1'b0;
                    st_q <= S_Z_VEL;
                end

                S_Z_VEL: begin
                    if (!ph_q) ph_q <= 1'b1;
                    else begin ph_q <= 1'b0; st_q <= S_Z_D; end
                end

                S_Z_D: begin
                    if (!ph_q) ph_q <= 1'b1;
                    else begin ph_q <= 1'b0; st_q <= S_Z_END; end
                end

                S_Z_END: begin
                    ph_q <= 1'b0;
                    st_q <= S_DONE;
                end

                S_DONE: begin
                    if (kill_run_q) begin
                        rate_sp_q[0] <= 16'sd0;
                        rate_sp_q[1] <= 16'sd0;
                        rate_sp_q[2] <= 16'sd0;
                        thr_o        <= 16'd0;
                        landed_q     <= 1'b0;
                    end else begin
                        rate_sp_q[0] <= HAS_ATT ? rate_tmp_q[0] : sat_sym16($signed({{9{roll_sp_q[15]}}, roll_sp_q}), rate_max_q);
                        rate_sp_q[1] <= HAS_ATT ? rate_tmp_q[1] : sat_sym16($signed({{9{pitch_sp_q[15]}}, pitch_sp_q}), rate_max_q);
                        rate_sp_q[2] <= yaw_sp_q;
                        if (!HAS_Z || (mode_run_q == M_MANUAL)) begin
                            thr_o    <= clamp_u16($signed({9'd0, thr_rc_run_q}), thr_max_q);
                            landed_q <= 1'b0;
                        end else if (landed_ev) begin
                            thr_o    <= 16'd0;
                            landed_q <= 1'b1;
                        end else begin
                            thr_o    <= thr_pd_q;
                            landed_q <= 1'b0;
                        end
                        if (HAS_Z)
                            prev_vz_q <= vel_run_q[Z_IDX_I];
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
        prod_q <= mul_a_q * mul_b_q;

        case (st_q)
            S_IDLE: begin
                if (start_ev) begin
                    for (i_dp = 0; i_dp < AXES; i_dp = i_dp + 1) begin
                        pos_run_q[i_dp] <= state_valid_i ? $signed(pos_i[i_dp*16 +: 16]) : pos_in_q[i_dp];
                        vel_run_q[i_dp] <= state_valid_i ? $signed(vel_i[i_dp*16 +: 16]) : vel_in_q[i_dp];
                    end
                    att_run_q[0]  <= state_valid_i ? $signed(att_i[15:0])  : att_in_q[0];
                    att_run_q[1]  <= state_valid_i ? $signed(att_i[31:16]) : att_in_q[1];
                    rc_db_q_r[0]  <= apply_db(rc_valid_i ? rc_extract(rc_data_i, ch_r_q) : rc_ch_q[0], rc_mid_q, rc_db_q);
                    rc_db_q_r[1]  <= apply_db(rc_valid_i ? rc_extract(rc_data_i, ch_p_q) : rc_ch_q[1], rc_mid_q, rc_db_q);
                    rc_db_q_r[2]  <= apply_db(rc_valid_i ? rc_extract(rc_data_i, ch_y_q) : rc_ch_q[3], rc_mid_q, rc_db_q);
                    thr_rc_run_q  <= rc_valid_i ? rc_extract(rc_data_i, ch_t_q) : rc_ch_q[2];
                    mode_run_q    <= mode_eff_w;
                    kill_run_q    <= fs_kill_w;

                    vx_sp_q       <= 16'sd0;
                    vy_sp_q       <= 16'sd0;
                    vz_sp_q       <= 16'sd0;
                    roll_sp_q     <= 16'sd0;
                    pitch_sp_q    <= 16'sd0;
                    yaw_sp_q      <= 16'sd0;
                    rate_tmp_q[0] <= 16'sd0;
                    rate_tmp_q[1] <= 16'sd0;
                    tmp25_q       <= 25'sd0;
                    thr_pd_q      <= 16'd0;
                    mul_a_q       <= 17'sd0;
                    mul_b_q       <= 16'sd0;
                end
            end

            S_RC_R: begin
                if (!ph_q) begin
                    mul_a_q <= rc_db_q_r[0];
                    mul_b_q <= {8'd0, rc_scale_xy_q};
                end
            end

            S_RC_P: begin
                if (!ph_q) begin
                    roll_sp_q <= sat_sym16(prod25, tilt_max_q);
                    mul_a_q   <= rc_db_q_r[1];
                    mul_b_q   <= {8'd0, rc_scale_xy_q};
                end
            end

            S_RC_Y: begin
                if (!ph_q) begin
                    pitch_sp_q <= sat_sym16(prod25, tilt_max_q);
                    mul_a_q    <= rc_db_q_r[2];
                    mul_b_q    <= {8'd0, rc_scale_yaw_q};
                end
            end

            S_XY_DEC: begin
                yaw_sp_q <= sat_sym16(prod25, rate_max_q);
                if (mode_run_q == M_LAND) begin
                    vx_sp_q <= 16'sd0;
                    vy_sp_q <= 16'sd0;
                end
            end

            S_POS_X: begin
                if (!ph_q) begin
                    mul_a_q <= err_px_w;
                    mul_b_q <= kp_pos_xy_q;
                end
            end

            S_POS_Y: begin
                if (!ph_q) begin
                    vx_sp_q <= sat_sym16(prod25, vel_max_q);
                    mul_a_q <= err_py_w;
                    mul_b_q <= kp_pos_xy_q;
                end
            end

            S_VEL_PREP: begin
                vy_sp_q <= sat_sym16(prod25, vel_max_q);
            end

            S_VEL_X: begin
                if (!ph_q) begin
                    mul_a_q <= err_vx_w;
                    mul_b_q <= kp_vel_xy_q;
                end
            end

            S_VEL_Y: begin
                if (!ph_q) begin
                    pitch_sp_q <= sat_sym16(prod25, tilt_max_q);
                    mul_a_q    <= err_vy_w;
                    mul_b_q    <= -kp_vel_xy_q; // FLU: +Y accel -> negative roll angle
                end
            end

            S_ATT_CAP: begin
                roll_sp_q <= sat_sym16(prod25, tilt_max_q);
            end

            S_ATT_R: begin
                if (!ph_q) begin
                    mul_a_q <= err_ar_w;
                    mul_b_q <= kp_roll_q;
                end
            end

            S_ATT_P: begin
                if (!ph_q) begin
                    rate_tmp_q[0] <= sat_sym16(prod25, rate_max_q);
                    mul_a_q       <= err_ap_w;
                    mul_b_q       <= kp_pitch_q;
                end
            end

            S_ATT_END: begin
                rate_tmp_q[1] <= sat_sym16(prod25, rate_max_q);
            end

            S_Z_POS: begin
                if (!ph_q) begin
                    if (mode_run_q == M_LAND) begin
                        vz_sp_q <= -$signed({1'b0, land_vz_q[14:0]});
                    end else begin
                        mul_a_q <= err_pz_w;
                        mul_b_q <= kp_pos_z_q;
                    end
                end
            end

            S_Z_VCAP: begin
                vz_sp_q <= sat_sym16(prod25, vel_max_q);
            end

            S_Z_VEL: begin
                if (!ph_q) begin
                    mul_a_q <= err_vz_w;
                    mul_b_q <= kp_vel_z_q;
                end
            end

            S_Z_D: begin
                if (!ph_q) begin
                    tmp25_q <= prod25;
                    mul_a_q <= dvz_w;
                    mul_b_q <= kd_vz_q;
                end
            end

            S_Z_END: begin
                thr_pd_q <= thr_pd_w;
            end

            default: ;
        endcase
    end

    //==========================================================================
    // Output packing & APB read mux
    //==========================================================================
    assign rate_sp_o = {rate_sp_q[2], rate_sp_q[1], rate_sp_q[0]};

    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;
        if (!aligned) begin
            reg_err = 1'b1;
        end else if (psp_ok) begin
            reg_rdata = {{16{rd_psp_w[15]}}, rd_psp_w};
        end else if (pin_ok) begin
            reg_rdata = {{16{rd_pin_w[15]}}, rd_pin_w};
        end else if (vin_ok) begin
            reg_rdata = {{16{rd_vin_w[15]}}, rd_vin_w};
        end else if (ain_ok) begin
            reg_rdata = {{16{rd_ain_w[15]}}, rd_ain_w};
        end else if (rcn_ok) begin
            reg_rdata = {16'd0, rd_rcn_w};
        end else if (rsp_ok) begin
            reg_rdata = {{16{rd_rsp_w[15]}}, rd_rsp_w};
            reg_err   = reg_pwrite;
        end else begin
            case (widx)
                10'd0: reg_rdata = {23'd0, irq_en_q, 3'b000, fs_ovr_en_q, mode_q, hw_trig_q, en_q};
                10'd1: reg_rdata = {23'd0, fs_kill_w, landed_q, fs_act_eff, mode_eff_w, done_q, ovr_q, busy_o};
                10'd2: begin reg_rdata = {16'd0, samples_q}; reg_err = reg_pwrite; end
                10'd3: begin reg_rdata = {16'd0, overrun_q}; reg_err = reg_pwrite; end
                10'd4: begin reg_rdata = {8'd0, INFO_RCN, HAS_ATT, HAS_Z, INFO_AX, VERSION}; reg_err = reg_pwrite; end
                10'd5: reg_rdata = {rate_max_q, tilt_max_q};
                10'd6: reg_rdata = {thr_max_q, thr_hover_q};
                10'd7: reg_rdata = {h_land_q, land_vz_q};
                10'd8: reg_rdata = {rc_mid_q, 1'b0, ch_y_q, 1'b0, ch_t_q, 1'b0, ch_p_q, 1'b0, ch_r_q};
                10'd9: reg_rdata = {8'd0, rc_db_q, rc_scale_yaw_q, rc_scale_xy_q};
                10'd10: reg_rdata = {kp_vel_xy_q, kp_pos_xy_q};
                10'd11: reg_rdata = {kp_vel_z_q, kp_pos_z_q};
                10'd12: reg_rdata = {vel_max_q, kd_vz_q};
                10'd13: reg_rdata = {kp_pitch_q, kp_roll_q};
                10'd68: begin reg_rdata = {16'd0, thr_o}; reg_err = reg_pwrite; end
                10'd69: begin reg_rdata = {vy_sp_q, vx_sp_q}; reg_err = reg_pwrite; end
                10'd70: begin reg_rdata = {pitch_sp_q, roll_sp_q}; reg_err = reg_pwrite; end
                default: reg_err = 1'b1;
            endcase
        end
    end

endmodule
