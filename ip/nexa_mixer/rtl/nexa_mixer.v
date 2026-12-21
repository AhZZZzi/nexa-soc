//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_mixer.v
//  Module      : nexa_mixer
//  Description : Motor mixer. Turns the three axis commands of the rate PID
//                (roll, pitch, yaw) and the throttle into one command per motor:
//                  raw[m] = (thr*Ct[m] + roll*Cr[m] + pitch*Cp[m] + yaw*Cy[m]) >> 6
//                Programmable mixing matrix (64 = 1.0) supporting Quad X/+,
//                Hexa, Octo, Tri, etc. Includes "airmode" desaturation across
//                all active motors so torque authority is preserved near limits.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.1
//  Datapath    : Serial, ONE shared signed 9x17 multiplier + 28-bit accumulator.
//                ~15 clocks/motor (~65 clocks for 4 motors). Pure IEEE 1364-2001
//                Verilog, ASIC/OpenLane & FPGA portable, zero vendor primitives.
//  Sample bus  : in_valid_i (1-clock pulse) with in_data_i = {yaw, pitch, roll}
//                (16-bit signed). out_valid_o (1-clock pulse) with out_data_o
//                = {motor N-1 .. motor 0} (16 bits each, 0..MAXC).
//  Registers   : APB slave, byte offsets (N_MOT = 1..16)
//                0x00 CTRL     [0] EN  [1] ARM  [2] AIRMODE  [3] THR_EXT
//                0x04 STATUS   [0] BUSY  [1] OVERRUN (W1C)  [2] SAT  [3] ARMED
//                0x08 THR      throttle 0..2047 (when THR_EXT = 0)
//                0x0C MINC     lowest armed command (default 48)
//                0x10 MAXC     highest command (default 2047)
//                0x14 SAMPLES  samples processed (RO)
//                0x18 OVERRUN  dropped samples (RO)
//                0x1C INFO     [7:0] version (0x01) [15:8] N_MOT (RO)
//                0x20 + 4m     MIX[m] [7:0] Ct [15:8] Cr [23:16] Cp [31:24] Cy
//                0x60 + 4m     OUT[m] last motor command (RO)
//                Matrix, MINC and MAXC are locked while BUSY.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_mixer #(
    parameter N_MOT = 4                      // 1 .. 16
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
    input  wire [47:0]          in_data_i,        // {yaw, pitch, roll}
    input  wire [15:0]          thr_ext_i,        // external throttle (THR_EXT = 1)
    input  wire                 arm_i,            // 0 forces all commands to 0

    output reg                  out_valid_o,
    output wire [N_MOT*16-1:0]  out_data_o,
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

    localparam MOT_W = min_aw(N_MOT);
    localparam [MOT_W-1:0] MOT_ONE = 1;

    localparam [7:0] VERSION = 8'd1;
    localparam [7:0] INFO_N  = N_MOT[7:0];

    localparam [2:0] S_IDLE = 3'd0,
                     S_MAC  = 3'd1,
                     S_OFF  = 3'd2,
                     S_OUT  = 3'd3,
                     S_DONE = 3'd4;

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

    function [31:0] merge;
        input [31:0] old;
        input [31:0] nw;
        input [3:0]  st;
        begin
            merge = { st[3] ? nw[31:24] : old[31:24],
                      st[2] ? nw[23:16] : old[23:16],
                      st[1] ? nw[15:8]  : old[15:8],
                      st[0] ? nw[7:0]   : old[7:0] };
        end
    endfunction

    function [31:0] default_row;
        input integer m;
        begin
            case (m)
                0:       default_row = 32'hC040C040;   // thr +1, roll -1, pitch +1, yaw -1
                1:       default_row = 32'h40C0C040;   // thr +1, roll -1, pitch -1, yaw +1
                2:       default_row = 32'h40404040;   // thr +1, roll +1, pitch +1, yaw +1
                3:       default_row = 32'hC0C04040;   // thr +1, roll +1, pitch -1, yaw -1
                default: default_row = 32'h00000000;
            endcase
        end
    endfunction

    //==========================================================================
    // state & storage
    //==========================================================================
    reg [2:0]        st_q;
    reg [MOT_W-1:0]  m_q;
    reg [1:0]        k_q;
    reg [1:0]        ph_q;

    reg              en_q, arm_q, air_q, thrext_q, ovr_q, sat_q, armed_q;
    reg [11:0]       thr_q, minc_q, maxc_q;
    reg [15:0]       samples_q, overrun_q;
    reg [31:0]       coef_q [0:N_MOT-1];
    reg [15:0]       out_q  [0:N_MOT-1];

    // Non-reset datapath states (initialised before use per sample)
    reg signed [16:0] in_q [0:2];                 // roll, pitch, yaw
    reg signed [16:0] thrv_q;
    reg               armed_run_q;
    reg [11:0]        minc_run_q, maxc_run_q;
    reg signed [21:0] raw_q [0:N_MOT-1];
    reg signed [21:0] rmax_q, rmin_q, off_q;
    reg               satacc_q;
    reg               any_q;
    reg [N_MOT-1:0]   act_v;

    // Shared 9x17 multiplier & 28-bit accumulator (4 * 9b * 17b <= 28-bit signed)
    reg signed [8:0]  mul_a_q;
    reg signed [16:0] mul_b_q;
    reg signed [25:0] prod_q;
    reg signed [27:0] acc_q;
    reg signed [8:0]  sel_a;
    reg signed [16:0] sel_b;

    assign busy_o = (st_q != S_IDLE);

    integer i;

    //--------------------------------------------------------------------------
    // Bit-sliced APB address decode (replaces integer loop compares)
    //   0x20..0x5C MIX[m] : widx = 8..23
    //   0x60..0x9C OUT[m] : widx = 24..39
    //--------------------------------------------------------------------------
    wire [9:0]       mix_off  = widx - 10'd8;
    wire             mix_ok   = (widx >= 10'd8) && (mix_off < N_MOT[9:0]);
    wire [MOT_W-1:0] mix_idx  = mix_off[MOT_W-1:0];

    wire [9:0]       out_off  = widx - 10'd24;
    wire             out_ok   = (widx >= 10'd24) && (out_off < N_MOT[9:0]);
    wire [MOT_W-1:0] out_idx  = out_off[MOT_W-1:0];

    //--------------------------------------------------------------------------
    // Operand selection: coefficient k of motor m times input k
    //--------------------------------------------------------------------------
    wire        [31:0] row    = coef_q[m_q];
    wire signed [16:0] in_0_w = in_q[0];
    wire signed [16:0] in_1_w = in_q[1];
    wire signed [16:0] in_2_w = in_q[2];

    always @* begin
        case (k_q)
            2'd0:    begin sel_a = {row[7],  row[7:0]};   sel_b = thrv_q; end
            2'd1:    begin sel_a = {row[15], row[15:8]};  sel_b = in_0_w; end
            2'd2:    begin sel_a = {row[23], row[23:16]}; sel_b = in_1_w; end
            default: begin sel_a = {row[31], row[31:24]}; sel_b = in_2_w; end
        endcase
    end

    wire signed [27:0] acc_n   = (k_q == 2'd0) ? {{2{prod_q[25]}}, prod_q} : (acc_q + {{2{prod_q[25]}}, prod_q});
    wire signed [27:0] raw_s28 = acc_n >>> 6;
    wire signed [21:0] raw_new = raw_s28[21:0];

    // Desaturation offset
    wire signed [21:0] maxc_s = {10'd0, maxc_run_q};
    wire signed [21:0] minc_s = {10'd0, minc_run_q};
    wire signed [21:0] off_a  = (rmax_q > maxc_s) ? (maxc_s - rmax_q) : 22'sd0;
    wire signed [21:0] off_b  = ((rmin_q + off_a) < minc_s) ? (minc_s - rmin_q) : off_a;

    // Output clamp for motor m_q
    wire signed [21:0] vsum   = raw_q[m_q] + off_q;
    wire signed [21:0] vcl    = (vsum > maxc_s) ? maxc_s : ((vsum < minc_s) ? minc_s : vsum);
    wire               vsat   = (vsum != vcl);

    wire [11:0] thr_lim = thrext_q ? ((thr_ext_i > 16'd2047) ? 12'd2047 : thr_ext_i[11:0])
                                   : ((thr_q > 12'd2047) ? 12'd2047 : thr_q);

    wire [MOT_W:0] mot_last_v = N_MOT[MOT_W:0] - {{MOT_W{1'b0}}, 1'b1};
    wire           last_mot   = ({1'b0, m_q} == mot_last_v);

    wire [31:0] wr32_thr  = merge({20'd0, thr_q},  reg_wdata, reg_wstrb);
    wire [31:0] wr32_minc = merge({20'd0, minc_q}, reg_wdata, reg_wstrb);
    wire [31:0] wr32_maxc = merge({20'd0, maxc_q}, reg_wdata, reg_wstrb);
    wire [31:0] rd_coef_w = mix_ok ? coef_q[mix_idx] : 32'd0;
    wire [15:0] rd_out_w  = out_ok ? out_q[out_idx]  : 16'd0;
    wire [31:0] wr32_coef = merge(rd_coef_w, reg_wdata, reg_wstrb);

    wire _unused_ok = &{1'b0, reg_rd, reg_addr[1:0], raw_s28[27:22], vcl[21:12],
                        wr32_thr[31:12], wr32_minc[31:12], wr32_maxc[31:12]};

    //==========================================================================
    // Main FSM & async-reset registers
    //==========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st_q        <= S_IDLE;
            m_q         <= {MOT_W{1'b0}};
            k_q         <= 2'd0;
            ph_q        <= 2'd0;
            en_q        <= 1'b0;
            arm_q       <= 1'b0;
            air_q       <= 1'b1;
            thrext_q    <= 1'b0;
            ovr_q       <= 1'b0;
            sat_q       <= 1'b0;
            armed_q     <= 1'b0;
            thr_q       <= 12'd0;
            minc_q      <= 12'd48;
            maxc_q      <= 12'd2047;
            samples_q   <= 16'd0;
            overrun_q   <= 16'd0;
            out_valid_o <= 1'b0;
            for (i = 0; i < N_MOT; i = i + 1) begin
                coef_q[i] <= default_row(i);
                out_q[i]  <= 16'd0;
            end
        end else begin
            out_valid_o <= 1'b0;

            // ---------------- register writes ----------------
            if (reg_wr) begin
                if (widx == 10'd0 && reg_wstrb[0]) begin
                    en_q     <= reg_wdata[0];
                    arm_q    <= reg_wdata[1];
                    air_q    <= reg_wdata[2];
                    thrext_q <= reg_wdata[3];
                end else if (widx == 10'd1) begin
                    if (reg_wstrb[0] && reg_wdata[1]) ovr_q <= 1'b0;
                end else if (widx == 10'd2) begin
                    thr_q <= wr32_thr[11:0];
                end else if (st_q == S_IDLE) begin
                    if (widx == 10'd3)      minc_q <= wr32_minc[11:0];
                    else if (widx == 10'd4) maxc_q <= wr32_maxc[11:0];
                    else if (mix_ok)        coef_q[mix_idx] <= wr32_coef;
                end
            end

            // ---------------- sample processing FSM ----------------
            case (st_q)
                S_IDLE: begin
                    if (in_valid_i) begin
                        if (!en_q) begin
                            for (i = 0; i < N_MOT; i = i + 1) out_q[i] <= 16'd0;
                            armed_q     <= 1'b0;
                            sat_q       <= 1'b0;
                            out_valid_o <= 1'b1;
                        end else begin
                            m_q  <= {MOT_W{1'b0}};
                            k_q  <= 2'd0;
                            ph_q <= 2'd0;
                            st_q <= S_MAC;
                        end
                    end
                end

                S_MAC: begin
                    case (ph_q)
                        2'd0:    ph_q <= 2'd1;
                        2'd1:    ph_q <= 2'd2;
                        default: begin
                            ph_q <= 2'd0;
                            if (k_q == 2'd3) begin
                                k_q <= 2'd0;
                                if (last_mot) st_q <= S_OFF;
                                else          m_q  <= m_q + MOT_ONE;
                            end else begin
                                k_q <= k_q + 2'd1;
                            end
                        end
                    endcase
                end

                S_OFF: begin
                    m_q  <= {MOT_W{1'b0}};
                    st_q <= S_OUT;
                end

                S_OUT: begin
                    out_q[m_q] <= (armed_run_q && act_v[m_q]) ? {4'd0, vcl[11:0]} : 16'd0;
                    if (last_mot) st_q <= S_DONE;
                    else          m_q  <= m_q + MOT_ONE;
                end

                S_DONE: begin
                    out_valid_o <= 1'b1;
                    samples_q   <= samples_q + 16'd1;
                    sat_q       <= satacc_q;
                    armed_q     <= armed_run_q;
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
                    in_q[0]     <= {in_data_i[15], in_data_i[15:0]};
                    in_q[1]     <= {in_data_i[31], in_data_i[31:16]};
                    in_q[2]     <= {in_data_i[47], in_data_i[47:32]};
                    thrv_q      <= {5'd0, thr_lim};
                    armed_run_q <= arm_q & arm_i;
                    minc_run_q  <= minc_q;
                    maxc_run_q  <= maxc_q;
                    satacc_q    <= 1'b0;
                    any_q       <= 1'b0;
                end
            end

            S_MAC: begin
                case (ph_q)
                    2'd0: begin
                        mul_a_q <= sel_a;
                        mul_b_q <= sel_b;
                    end
                    2'd1: begin
                        prod_q <= mul_a_q * mul_b_q;
                    end
                    default: begin
                        acc_q <= acc_n;
                        if (k_q == 2'd3) begin
                            raw_q[m_q] <= raw_new;
                            act_v[m_q] <= (row != 32'd0);
                            if (row != 32'd0) begin
                                any_q <= 1'b1;
                                if (!any_q) begin
                                    rmax_q <= raw_new;
                                    rmin_q <= raw_new;
                                end else begin
                                    if (raw_new > rmax_q) rmax_q <= raw_new;
                                    if (raw_new < rmin_q) rmin_q <= raw_new;
                                end
                            end
                        end
                    end
                endcase
            end

            S_OFF: begin
                off_q <= air_q ? off_b : 22'sd0;
            end

            S_OUT: begin
                if (vsat && act_v[m_q]) satacc_q <= 1'b1;
            end

            default: ;
        endcase
    end

    //==========================================================================
    // Outputs and APB register read mux
    //==========================================================================
    genvar g;
    generate
        for (g = 0; g < N_MOT; g = g + 1) begin : g_out
            assign out_data_o[g*16 +: 16] = out_q[g];
        end
    endgenerate

    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;
        if (mix_ok) begin
            reg_rdata = rd_coef_w;
        end else if (out_ok) begin
            reg_rdata = {16'd0, rd_out_w};
            reg_err   = reg_pwrite;
        end else begin
            case (widx)
                10'd0: reg_rdata = {28'd0, thrext_q, air_q, arm_q, en_q};
                10'd1: reg_rdata = {28'd0, armed_q, sat_q, ovr_q, busy_o};
                10'd2: reg_rdata = {20'd0, thr_q};
                10'd3: reg_rdata = {20'd0, minc_q};
                10'd4: reg_rdata = {20'd0, maxc_q};
                10'd5: begin reg_rdata = {16'd0, samples_q};  reg_err = reg_pwrite; end
                10'd6: begin reg_rdata = {16'd0, overrun_q};  reg_err = reg_pwrite; end
                10'd7: begin reg_rdata = {16'd0, INFO_N, VERSION}; reg_err = reg_pwrite; end
                default: reg_err = 1'b1;
            endcase
        end
    end

endmodule
