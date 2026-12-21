//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_pid.v
//  Module      : nexa_pid
//  Description : Hardware rate controller (PID + feed-forward) for the fast
//                flight loop. One sample per loop tick: the measured rates of
//                all axes go in, the control commands of all axes come out.
//                Per axis:
//                  err   = sp - meas
//                  P     = Kp * err
//                  I     = clamp(I_old + Ki * err, +-ILIM)       (anti-windup)
//                  D     = low-pass(Kd * (prev_meas - meas))      (on measurement)
//                  FF    = Kff * (sp - prev_sp)
//                  out   = clamp(P + I + D + FF, +-OLIM)
//                Gains are Q8.8 (0x0100 = 1.0). D low-pass: d_f += (d - d_f)*ALPHA/256.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.1
//  Datapath    : Serial, ONE shared signed 26x17 multiplier and ONE shared
//                temporary term register across all terms/axes (~18 clocks/axis,
//                ~55 clocks for 3 axes). Pure IEEE 1364-2001 Verilog, portable
//                across ASIC (OpenLane) and FPGA, zero vendor primitives.
//  Sample bus  : in_valid_i (1-clock pulse) with in_data_i = {axis N-1 .. axis 0},
//                16-bit signed rates. out_valid_o (1-clock pulse) with out_data_o
//                held until next result. Samples arriving while busy are dropped
//                and counted in OVERRUN.
//  Registers   : APB slave, byte offsets (AXES = 1..7)
//                0x00 CTRL     [0] EN  [1] SP_EXT  [2] IHOLD  [3] ICLR (self-clr)
//                0x04 STATUS   [0] BUSY (RO)  [1] OVERRUN seen (W1C)
//                              [4+AXES-1:4] axis saturated at last sample (RO)
//                0x08 SAMPLES  samples processed (RO)
//                0x0C OVERRUN  dropped samples (RO)
//                0x10 + 4a     SP[a]    setpoint, signed 16-bit (SP_EXT = 0)
//                0x20 + 0x20a  axis a: +0x00 KP +0x04 KI +0x08 KD +0x0C KFF
//                              (signed Q8.8) +0x10 DALPHA (0..255)
//                              +0x14 ILIM (u16) +0x18 OLIM ([14:0] = 0..32767)
//                0x100 + 4a    OUT[a]   last output (RO)
//                0x110 + 4a    INTEG[a] integrator (RO)
//                0x120         INFO     [7:0] version (0x01) [15:8] AXES (RO)
//                Gains/limits are locked while BUSY. Unmapped/RO write -> PSLVERR.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_pid #(
    parameter AXES = 3                       // 1 .. 7
) (
    input  wire                 clk,
    input  wire                 rst_n,

    // ---------------- APB register slave ----------------
    input  wire                 psel,
    input  wire                 penable,
    input  wire                 pwrite,
    input  wire [11:0]          paddr,
    input  wire [31:0]          pwdata,
    input  wire [3:0]           pstrb,
    output wire [31:0]          prdata,
    output wire                 pready,
    output wire                 pslverr,

    // ---------------- sample bus ----------------
    input  wire                 in_valid_i,
    input  wire [AXES*16-1:0]   in_data_i,
    input  wire [AXES*16-1:0]   sp_ext_i,

    input  wire                 ihold_i,
    input  wire                 iclr_i,

    output reg                  out_valid_o,
    output wire [AXES*16-1:0]   out_data_o,
    output wire                 busy_o
);

    function integer min_aw;
        input integer depth;
        integer v;
        begin
            v = depth - 1;
            min_aw = 0;
            while (v > 0) begin
                v = v >> 1;
                min_aw = min_aw + 1;
            end
            if (min_aw < 1) min_aw = 1;
        end
    endfunction

    localparam AX_W = min_aw(AXES);
    localparam [AX_W-1:0] AX_ONE = 1;

    localparam [7:0] VERSION = 8'd1;
    localparam [7:0] INFO_AX = AXES[7:0];

    localparam [2:0] S_IDLE = 3'd0,
                     S_PREP = 3'd1,
                     S_MUL  = 3'd2,
                     S_FIN1 = 3'd3,
                     S_FIN3 = 3'd4,
                     S_DONE = 3'd5;

    //==========================================================================
    // register interface
    //==========================================================================
    wire        reg_wr, reg_rd, reg_pwrite;
    wire [11:0] reg_addr;
    wire [31:0] reg_wdata;
    wire [3:0]  reg_wstrb;
    reg  [31:0] reg_rdata;
    reg         reg_err;

    nexa_apb_regif #(.ADDR_W(12), .DATA_W(32)) u_apb (
        .clk(clk), .rst_n(rst_n),
        .psel(psel), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .pstrb(pstrb), .prdata(prdata), .pready(pready), .pslverr(pslverr),
        .reg_wr(reg_wr), .reg_rd(reg_rd), .reg_pwrite(reg_pwrite), .reg_addr(reg_addr),
        .reg_wdata(reg_wdata), .reg_wstrb(reg_wstrb), .reg_rdata(reg_rdata), .reg_err(reg_err)
    );

    wire [9:0] widx = reg_addr[11:2];

    function [15:0] merge16;
        input [15:0] old;
        input [15:0] nw;
        input [1:0]  st;
        begin
            merge16 = { st[1] ? nw[15:8] : old[15:8],
                        st[0] ? nw[7:0]  : old[7:0] };
        end
    endfunction

    //==========================================================================
    // state & storage
    //==========================================================================
    reg [2:0]        st_q;
    reg [AX_W-1:0]   ax_q;
    reg [2:0]        step_q;
    reg [1:0]        ph_q;

    reg              en_q, spext_q, ihold_q, iclr_pend_q, ovr_q;
    reg [15:0]       samples_q, overrun_q;
    reg [AXES-1:0]   sat_q;
    reg [AXES-1:0]   init_q;                 // 1 = suppress D/FF kick on next sample

    // APB-accessible configuration & outputs (async reset)
    reg signed [15:0] sp_q    [0:AXES-1];
    reg signed [15:0] kp_q    [0:AXES-1];
    reg signed [15:0] ki_q    [0:AXES-1];
    reg signed [15:0] kd_q    [0:AXES-1];
    reg signed [15:0] kff_q   [0:AXES-1];
    reg        [7:0]  dal_q   [0:AXES-1];
    reg        [15:0] ilim_q  [0:AXES-1];
    reg        [15:0] olim_q  [0:AXES-1];
    reg signed [31:0] integ_q [0:AXES-1];
    reg signed [15:0] out_q   [0:AXES-1];

    // Non-reset datapath states & shared pipeline temporaries
    reg signed [31:0] df_q    [0:AXES-1];
    reg signed [15:0] pmeas_q [0:AXES-1];
    reg signed [15:0] psp_q   [0:AXES-1];
    reg signed [15:0] meas_q  [0:AXES-1];
    reg signed [15:0] spv_q   [0:AXES-1];
    reg               iclr_run_q;

    reg signed [16:0] err_q, dm_q, dsp_q;
    reg signed [31:0] dfe_q, ioldeff_q;
    reg signed [31:0] tmp_q, integc_q, dnew_q, oraw_q;

    // Single shared 26x17 signed multiplier
    reg signed [25:0] mul_a_q;
    reg signed [16:0] mul_b_q;
    reg signed [42:0] prod_q;
    reg signed [25:0] sel_a;
    reg signed [16:0] sel_b;

    assign busy_o = (st_q != S_IDLE);

    integer i, i_dp;

    //--------------------------------------------------------------------------
    // Bit-sliced APB address decode (replaces integer loop compares)
    //   0x10..0x1C   SP[0..3]    : widx = 4..7    (or extended 0x200+4a = 128..134)
    //   0x20..0xFC   AXIS 0..6   : widx = 8..63   (ax_slot = 0..6, param = 0..6)
    //   0x100..0x10C OUT[0..3]   : widx = 64..67  (or extended 0x220+4a = 136..142)
    //   0x110..0x11C INTEG[0..3] : widx = 68..71  (or extended 0x240+4a = 144..150)
    //   0x120        INFO        : widx = 72
    //--------------------------------------------------------------------------
    localparam [9:0] LEG_CAP = (AXES < 4) ? AXES[9:0] : 10'd4;

    wire [9:0]      sp_leg_off = widx - 10'd4;
    wire [9:0]      sp_ext_off = widx - 10'd128;
    wire            sp_leg_ok  = (widx >= 10'd4)   && (sp_leg_off < LEG_CAP);
    wire            sp_ext_ok  = (widx >= 10'd128) && (sp_ext_off < AXES[9:0]);
    wire            sp_ok      = sp_leg_ok | sp_ext_ok;
    wire [AX_W-1:0] sp_idx     = sp_ext_ok ? sp_ext_off[AX_W-1:0] : sp_leg_off[AX_W-1:0];

    wire [6:0]      ax_slot    = widx[9:3] - 7'd1;
    wire            ax_ok      = (widx[9:3] >= 7'd1) && ({1'b0, ax_slot} < AXES[7:0]) && (widx[2:0] <= 3'd6);
    wire [AX_W-1:0] ax_ridx    = ax_slot[AX_W-1:0];

    wire [9:0]      out_leg_off = widx - 10'd64;
    wire [9:0]      out_ext_off = widx - 10'd136;
    wire            out_ok      = ((widx >= 10'd64) && (out_leg_off < LEG_CAP)) ||
                                  ((widx >= 10'd136) && (out_ext_off < AXES[9:0]));
    wire [AX_W-1:0] out_idx     = (widx >= 10'd136) ? out_ext_off[AX_W-1:0] : out_leg_off[AX_W-1:0];

    wire [9:0]      int_leg_off = widx - 10'd68;
    wire [9:0]      int_ext_off = widx - 10'd144;
    wire            int_ok      = ((widx >= 10'd68) && (int_leg_off < LEG_CAP)) ||
                                  ((widx >= 10'd144) && (int_ext_off < AXES[9:0]));
    wire [AX_W-1:0] int_idx     = (widx >= 10'd144) ? int_ext_off[AX_W-1:0] : int_leg_off[AX_W-1:0];

    //--------------------------------------------------------------------------
    // Multiplier operand selection (wire array reads avoid Icarus @* warnings)
    //--------------------------------------------------------------------------
    wire signed [15:0] cur_kp_w  = kp_q[ax_q];
    wire signed [15:0] cur_ki_w  = ki_q[ax_q];
    wire signed [15:0] cur_kd_w  = kd_q[ax_q];
    wire signed [15:0] cur_kff_w = kff_q[ax_q];
    wire        [7:0]  cur_dal_w = dal_q[ax_q];
    wire signed [32:0] dsub      = {tmp_q[31], tmp_q} - {dfe_q[31], dfe_q};

    always @* begin
        sel_a = 26'sd0;
        sel_b = 17'sd0;
        case (step_q)
            3'd0:    begin sel_a = {{10{cur_kp_w[15]}},  cur_kp_w};  sel_b = err_q; end
            3'd1:    begin sel_a = {{10{cur_ki_w[15]}},  cur_ki_w};  sel_b = err_q; end
            3'd2:    begin sel_a = {{10{cur_kd_w[15]}},  cur_kd_w};  sel_b = dm_q;  end
            3'd3:    begin sel_a = dsub[25:0];                       sel_b = {9'd0, cur_dal_w}; end
            default: begin sel_a = {{10{cur_kff_w[15]}}, cur_kff_w}; sel_b = dsp_q; end
        endcase
    end

    //--------------------------------------------------------------------------
    // Saturation & rounding helpers
    //--------------------------------------------------------------------------
    function signed [31:0] clampv;
        input signed [31:0] v;
        input        [15:0] lim;
        reg signed [31:0] l;
        begin
            l = {16'd0, lim};
            if (v > l)       clampv = l;
            else if (v < -l) clampv = -l;
            else             clampv = v;
        end
    endfunction

    wire signed [42:0] prod_shr8  = prod_q >>> 8;
    wire signed [31:0] prod_s32   = prod_shr8[31:0];
    wire               ihold_eff  = ihold_q | ihold_i;
    wire signed [31:0] osat       = clampv(oraw_q, {1'b0, olim_q[ax_q][14:0]});
    wire               sat        = (oraw_q != osat);
    wire               push       = sat && (err_q != 17'sd0) && ((oraw_q > 0) == (err_q > 0));
    wire [AX_W:0]      ax_last_v  = AXES[AX_W:0] - {{AX_W{1'b0}}, 1'b1};
    wire               last_ax    = ({1'b0, ax_q} == ax_last_v);

    wire [15:0] wr16_sp  = merge16(sp_q[sp_idx],    reg_wdata[15:0], reg_wstrb[1:0]);
    wire [15:0] wr16_kp  = merge16(kp_q[ax_ridx],   reg_wdata[15:0], reg_wstrb[1:0]);
    wire [15:0] wr16_ki  = merge16(ki_q[ax_ridx],   reg_wdata[15:0], reg_wstrb[1:0]);
    wire [15:0] wr16_kd  = merge16(kd_q[ax_ridx],   reg_wdata[15:0], reg_wstrb[1:0]);
    wire [15:0] wr16_kff = merge16(kff_q[ax_ridx],  reg_wdata[15:0], reg_wstrb[1:0]);
    wire [15:0] wr16_il  = merge16(ilim_q[ax_ridx], reg_wdata[15:0], reg_wstrb[1:0]);
    wire [15:0] wr16_ol  = merge16(olim_q[ax_ridx], reg_wdata[15:0], reg_wstrb[1:0]);

    wire _unused_ok = &{1'b0, reg_rd, reg_addr[1:0], reg_wdata[31:16], reg_wstrb[3:2],
                        dsub[32:26], prod_shr8[42:32], osat[31:16]};

    //==========================================================================
    // Main FSM & async-reset registers
    //==========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st_q        <= S_IDLE;
            ax_q        <= {AX_W{1'b0}};
            step_q      <= 3'd0;
            ph_q        <= 2'd0;
            en_q        <= 1'b0;
            spext_q     <= 1'b0;
            ihold_q     <= 1'b0;
            iclr_pend_q <= 1'b0;
            ovr_q       <= 1'b0;
            samples_q   <= 16'd0;
            overrun_q   <= 16'd0;
            sat_q       <= {AXES{1'b0}};
            init_q      <= {AXES{1'b1}};
            out_valid_o <= 1'b0;
            for (i = 0; i < AXES; i = i + 1) begin
                sp_q[i]    <= 16'sd0;
                kp_q[i]    <= 16'sd0;
                ki_q[i]    <= 16'sd0;
                kd_q[i]    <= 16'sd0;
                kff_q[i]   <= 16'sd0;
                dal_q[i]   <= 8'd255;
                ilim_q[i]  <= 16'd500;
                olim_q[i]  <= 16'd1000;
                integ_q[i] <= 32'sd0;
                out_q[i]   <= 16'sd0;
            end
        end else begin
            out_valid_o <= 1'b0;

            // ---------------- register writes ----------------
            if (reg_wr) begin
                if (widx == 10'd0) begin
                    if (reg_wstrb[0]) begin
                        en_q    <= reg_wdata[0];
                        spext_q <= reg_wdata[1];
                        ihold_q <= reg_wdata[2];
                        if (reg_wdata[3]) iclr_pend_q <= 1'b1;
                    end
                end else if (widx == 10'd1) begin
                    if (reg_wstrb[0] && reg_wdata[1]) ovr_q <= 1'b0;
                end else if (sp_ok) begin
                    sp_q[sp_idx] <= wr16_sp;
                end else if ((st_q == S_IDLE) && ax_ok) begin
                    case (widx[2:0])
                        3'd0: kp_q[ax_ridx]   <= wr16_kp;
                        3'd1: ki_q[ax_ridx]   <= wr16_ki;
                        3'd2: kd_q[ax_ridx]   <= wr16_kd;
                        3'd3: kff_q[ax_ridx]  <= wr16_kff;
                        3'd4: if (reg_wstrb[0]) dal_q[ax_ridx] <= reg_wdata[7:0];
                        3'd5: ilim_q[ax_ridx] <= wr16_il;
                        3'd6: olim_q[ax_ridx] <= wr16_ol;
                        default: ;
                    endcase
                end
            end
            if (iclr_i) iclr_pend_q <= 1'b1;

            // ---------------- sample processing FSM ----------------
            case (st_q)
                S_IDLE: begin
                    if (in_valid_i) begin
                        if (!en_q) begin
                            for (i = 0; i < AXES; i = i + 1) begin
                                out_q[i]   <= 16'sd0;
                                integ_q[i] <= 32'sd0;
                            end
                            init_q      <= {AXES{1'b1}};
                            iclr_pend_q <= 1'b0;
                            sat_q       <= {AXES{1'b0}};
                            out_valid_o <= 1'b1;
                        end else begin
                            iclr_pend_q <= 1'b0;
                            ax_q        <= {AX_W{1'b0}};
                            st_q        <= S_PREP;
                        end
                    end
                end

                S_PREP: begin
                    step_q <= 3'd0;
                    ph_q   <= 2'd0;
                    st_q   <= S_MUL;
                end

                S_MUL: begin
                    case (ph_q)
                        2'd0:    ph_q <= 2'd1;
                        2'd1:    ph_q <= 2'd2;
                        default: begin
                            ph_q <= 2'd0;
                            if (step_q == 3'd4) st_q <= S_FIN1;
                            else                step_q <= step_q + 3'd1;
                        end
                    endcase
                end

                S_FIN1: begin
                    st_q <= S_FIN3;
                end

                S_FIN3: begin
                    out_q[ax_q]   <= osat[15:0];
                    sat_q[ax_q]   <= sat;
                    integ_q[ax_q] <= (ihold_eff || push) ? ioldeff_q : integc_q;
                    init_q[ax_q]  <= 1'b0;
                    if (last_ax) st_q <= S_DONE;
                    else begin
                        ax_q <= ax_q + AX_ONE;
                        st_q <= S_PREP;
                    end
                end

                S_DONE: begin
                    out_valid_o <= 1'b1;
                    samples_q   <= samples_q + 16'd1;
                    st_q        <= S_IDLE;
                end

                default: st_q <= S_IDLE;
            endcase

            if (in_valid_i && (st_q != S_IDLE)) begin
                overrun_q <= overrun_q + 16'd1;
                ovr_q     <= 1'b1;
            end
        end
    end

    //==========================================================================
    // Non-reset datapath (reduces ASIC async-reset tree fanout)
    //==========================================================================
    always @(posedge clk) begin
        case (st_q)
            S_IDLE: begin
                if (in_valid_i && en_q) begin
                    for (i_dp = 0; i_dp < AXES; i_dp = i_dp + 1) begin
                        meas_q[i_dp] <= in_data_i[i_dp*16 +: 16];
                        spv_q[i_dp]  <= spext_q ? sp_ext_i[i_dp*16 +: 16] : sp_q[i_dp];
                    end
                    iclr_run_q <= iclr_pend_q;
                end
            end

            S_PREP: begin
                err_q <= {spv_q[ax_q][15], spv_q[ax_q]} - {meas_q[ax_q][15], meas_q[ax_q]};
                if (init_q[ax_q] || iclr_run_q) begin
                    dm_q      <= 17'sd0;
                    dsp_q     <= 17'sd0;
                    dfe_q     <= 32'sd0;
                    ioldeff_q <= iclr_run_q ? 32'sd0 : integ_q[ax_q];
                end else begin
                    dm_q      <= {pmeas_q[ax_q][15], pmeas_q[ax_q]} - {meas_q[ax_q][15], meas_q[ax_q]};
                    dsp_q     <= {spv_q[ax_q][15], spv_q[ax_q]} - {psp_q[ax_q][15], psp_q[ax_q]};
                    dfe_q     <= df_q[ax_q];
                    ioldeff_q <= integ_q[ax_q];
                end
            end

            S_MUL: begin
                case (ph_q)
                    2'd0: begin
                        mul_a_q <= sel_a;
                        mul_b_q <= sel_b;
                        if (step_q == 3'd2) integc_q <= clampv(ioldeff_q + tmp_q, ilim_q[ax_q]);
                        if (step_q == 3'd4) dnew_q   <= dfe_q + tmp_q;
                    end
                    2'd1: begin
                        prod_q <= mul_a_q * mul_b_q;
                    end
                    default: begin
                        if (step_q == 3'd0)      oraw_q <= prod_s32;
                        else if (step_q == 3'd4) oraw_q <= oraw_q + prod_s32;
                        else                     tmp_q  <= prod_s32;
                    end
                endcase
            end

            S_FIN1: begin
                oraw_q <= oraw_q + integc_q + dnew_q;
            end

            S_FIN3: begin
                df_q[ax_q]    <= dnew_q;
                pmeas_q[ax_q] <= meas_q[ax_q];
                psp_q[ax_q]   <= spv_q[ax_q];
            end

            default: ;
        endcase
    end

    //==========================================================================
    // Outputs and APB register read mux
    //==========================================================================
    genvar g;
    generate
        for (g = 0; g < AXES; g = g + 1) begin : g_out
            assign out_data_o[g*16 +: 16] = out_q[g];
        end
    endgenerate

    wire signed [15:0] rd_sp_w   = sp_ok  ? sp_q[sp_idx]    : 16'sd0;
    wire signed [15:0] rd_kp_w   = ax_ok  ? kp_q[ax_ridx]   : 16'sd0;
    wire signed [15:0] rd_ki_w   = ax_ok  ? ki_q[ax_ridx]   : 16'sd0;
    wire signed [15:0] rd_kd_w   = ax_ok  ? kd_q[ax_ridx]   : 16'sd0;
    wire signed [15:0] rd_kff_w  = ax_ok  ? kff_q[ax_ridx]  : 16'sd0;
    wire        [7:0]  rd_dal_w  = ax_ok  ? dal_q[ax_ridx]  : 8'd0;
    wire        [15:0] rd_il_w   = ax_ok  ? ilim_q[ax_ridx] : 16'd0;
    wire        [15:0] rd_ol_w   = ax_ok  ? olim_q[ax_ridx] : 16'd0;
    wire signed [15:0] rd_out_w  = out_ok ? out_q[out_idx]  : 16'sd0;
    wire signed [31:0] rd_int_w  = int_ok ? integ_q[int_idx]: 32'sd0;

    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;
        if (sp_ok) begin
            reg_rdata = {{16{rd_sp_w[15]}}, rd_sp_w};
        end else if (ax_ok) begin
            case (widx[2:0])
                3'd0: reg_rdata = {{16{rd_kp_w[15]}},  rd_kp_w};
                3'd1: reg_rdata = {{16{rd_ki_w[15]}},  rd_ki_w};
                3'd2: reg_rdata = {{16{rd_kd_w[15]}},  rd_kd_w};
                3'd3: reg_rdata = {{16{rd_kff_w[15]}}, rd_kff_w};
                3'd4: reg_rdata = {24'd0, rd_dal_w};
                3'd5: reg_rdata = {16'd0, rd_il_w};
                default: reg_rdata = {16'd0, rd_ol_w};
            endcase
        end else if (out_ok) begin
            reg_rdata = {{16{rd_out_w[15]}}, rd_out_w};
            reg_err   = reg_pwrite;
        end else if (int_ok) begin
            reg_rdata = rd_int_w;
            reg_err   = reg_pwrite;
        end else begin
            case (widx)
                10'd0:  reg_rdata = {28'd0, 1'b0, ihold_q, spext_q, en_q};
                10'd1:  reg_rdata = {{(28-AXES){1'b0}}, sat_q, 2'd0, ovr_q, busy_o};
                10'd2:  begin reg_rdata = {16'd0, samples_q};         reg_err = reg_pwrite; end
                10'd3:  begin reg_rdata = {16'd0, overrun_q};         reg_err = reg_pwrite; end
                10'd72: begin reg_rdata = {16'd0, INFO_AX, VERSION};  reg_err = reg_pwrite; end
                default: reg_err = 1'b1;
            endcase
        end
    end

endmodule
