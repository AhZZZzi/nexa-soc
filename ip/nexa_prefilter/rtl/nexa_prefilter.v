//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_prefilter.v
//  Module      : nexa_prefilter
//  Description : Gyro prefilter / programmable IIR DSP of the fast flight loop.
//                Every axis goes through a cascade of NSEC biquad sections (DF-I):
//                  y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2] - a1*y[n-1] - a2*y[n-2]
//                Coefficients are Q2.14 (0x4000 = 1.0, range -2 .. +1.99994) and
//                are programmable per axis and per section (low-pass, notch,
//                band-stop, or cascaded filters). Default on reset: pass-through
//                (b0 = 1.0, b1 = b2 = a1 = a2 = 0).
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.1
//  Datapath    : Serial, ONE signed multiplier (24 x 16 bit) and ONE shared
//                44-bit accumulator (acc_q) across all taps/sections/axes, no
//                vendor primitives (ASIC/OpenLane/FPGA portable).
//                - Recursive states y[n-1], y[n-2] keep 8 extra fractional bits
//                  (24-bit Q16.8) and saturate safely before output rounding.
//                - About 19 clocks per section (~115 clocks for 3 axes x 2 sec).
//  Sample bus  : in_valid_i (1-clock pulse) with in_data_i = {axis N-1 .. axis 0},
//                16-bit signed rates. out_valid_o (1-clock pulse) with out_data_o
//                held until next result. Samples arriving while busy are dropped
//                and counted in OVERRUN.
//  Registers   : APB slave, byte offsets
//                0x00 CTRL     [0] EN (EN=0: bypass & re-arm state preset on EN=1)
//                0x04 STATUS   [0] BUSY (RO)  [1] OVERRUN seen (W1C)
//                0x08 SAMPLES  samples processed (RO)
//                0x0C OVERRUN  dropped samples (RO)
//                0x10 INFO     [7:0] version (0x01) [15:8] AXES [23:16] NSEC (RO)
//                0x40 + 0x20*(axis*NSEC + section) + 4*k : k = 0 B0, 1 B1, 2 B2,
//                              3 A1, 4 A2 (signed 16-bit, Q2.14). AXES*NSEC <= 16.
//                0x400 + 4*a   OUT[a] last output of axis a (RO)
//                Coefficients are locked while BUSY. Unmapped or RO-write -> PSLVERR.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_prefilter #(
    parameter AXES = 3,                      // 1 .. 8 (with AXES*NSEC <= 16)
    parameter NSEC = 2                       // biquad sections per axis, AXES*NSEC <= 16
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

    output reg                  out_valid_o,
    output wire [AXES*16-1:0]   out_data_o,
    output wire                 busy_o
);

    // Portable IEEE 1364-2001 address width computation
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

    localparam NSET  = AXES * NSEC;
    localparam AX_W  = min_aw(AXES);
    localparam SEC_W = min_aw(NSEC);
    localparam SET_W = min_aw(NSET);
    localparam CF_W  = min_aw(NSET * 5);

    localparam [AX_W-1:0]  AX_ONE  = 1;
    localparam [SEC_W-1:0] SEC_ONE = 1;
    localparam [SET_W-1:0] SET_ONE = 1;
    localparam [CF_W-1:0]  C_ZERO  = 0, C_ONE = 1, C_TWO = 2, C_THREE = 3, C_FOUR = 4;

    localparam [7:0] VERSION = 8'd1;
    localparam [7:0] INFO_AX = AXES[7:0];
    localparam [7:0] INFO_NS = NSEC[7:0];

    localparam [2:0] S_IDLE = 3'd0,
                     S_LOAD = 3'd1,
                     S_MAC  = 3'd2,
                     S_SAT  = 3'd3,
                     S_NEXT = 3'd4,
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

    function signed [15:0] merge16;
        input signed [15:0] old;
        input [15:0]        nw;
        input [1:0]         st;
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
    reg [SEC_W-1:0]  sec_q;
    reg [SET_W-1:0]  set_q;
    reg [2:0]        step_q;
    reg [1:0]        ph_q;

    reg              en_q, ovr_q;
    reg [15:0]       samples_q, overrun_q;
    reg [AXES-1:0]   init_q;                 // 1 = preset states on next sample

    // Programmable Q2.14 coefficients: 5 per set, set = axis * NSEC + section
    reg signed [15:0] cf_q [0:NSET*5-1];
    reg signed [15:0] out_q [0:AXES-1];

    // Non-reset datapath states (always initialised before read via init_q / S_IDLE)
    reg signed [15:0] x1_q [0:NSET-1];
    reg signed [15:0] x2_q [0:NSET-1];
    reg signed [23:0] y1_q [0:NSET-1];
    reg signed [23:0] y2_q [0:NSET-1];
    reg signed [15:0] meas_q [0:AXES-1];

    reg signed [15:0] xin_q;
    reg signed [15:0] x1e_q, x2e_q;
    reg signed [23:0] y1e_q, y2e_q;

    // Single shared 24x16 multiplier + single 44-bit accumulator
    reg signed [23:0] mul_a_q;
    reg signed [15:0] mul_b_q;
    reg signed [39:0] prod_q;
    reg signed [43:0] acc_q;
    reg signed [23:0] ynew_q;
    reg signed [23:0] sel_a;
    reg signed [15:0] sel_b;

    assign busy_o = (st_q != S_IDLE);

    integer i, i_dp;

    //--------------------------------------------------------------------------
    // Coefficient & output address decode (no 32-bit div/mod loops)
    //   coeff: 0x40 + 0x20*s + 4*k => widx[9:3] = 2 + s, widx[2:0] = k (0..4)
    //   out  : 0x400 + 4*a         => widx[9:4] = 16,    widx[3:0] = a
    //--------------------------------------------------------------------------
    wire [6:0] cf_slot_off = widx[9:3] - 7'd2;
    wire       cf_slot_ok  = (widx[9:3] >= 7'd2) &&
                             ({1'b0, cf_slot_off} < NSET[7:0]) &&
                             (widx[2:0] <= 3'd4);
    wire [6:0] cf_flat_idx = ({cf_slot_off[4:0], 2'b00} + {2'b00, cf_slot_off[4:0]}) +
                             {4'd0, widx[2:0]};

    wire       out_slot_ok = (widx[9:4] == 6'd16) && ({1'b0, widx[3:0]} < AXES[4:0]);

    wire [CF_W-1:0]  cf_idx_w    = cf_flat_idx[CF_W-1:0];
    wire [AX_W-1:0]  out_idx_w   = widx[AX_W-1:0];

    //--------------------------------------------------------------------------
    // Multiplier operand selection
    //--------------------------------------------------------------------------
    wire [CF_W-1:0] set_ext_w = {{(CF_W-SET_W){1'b0}}, set_q};
    wire [CF_W-1:0] cbase     = {set_ext_w[CF_W-3:0], 2'b00} + set_ext_w; // set * 5

    wire signed [15:0] tap_b0 = cf_q[cbase + C_ZERO];
    wire signed [15:0] tap_b1 = cf_q[cbase + C_ONE];
    wire signed [15:0] tap_b2 = cf_q[cbase + C_TWO];
    wire signed [15:0] tap_a1 = cf_q[cbase + C_THREE];
    wire signed [15:0] tap_a2 = cf_q[cbase + C_FOUR];

    always @* begin
        sel_a = 24'sd0;
        sel_b = 16'sd0;
        case (step_q)
            3'd0:    begin sel_a = {{8{xin_q[15]}}, xin_q}; sel_b = tap_b0; end
            3'd1:    begin sel_a = {{8{x1e_q[15]}}, x1e_q}; sel_b = tap_b1; end
            3'd2:    begin sel_a = {{8{x2e_q[15]}}, x2e_q}; sel_b = tap_b2; end
            3'd3:    begin sel_a = y1e_q;                   sel_b = tap_a1; end
            default: begin sel_a = y2e_q;                   sel_b = tap_a2; end
        endcase
    end

    //--------------------------------------------------------------------------
    // Saturation & rounding helpers
    //--------------------------------------------------------------------------
    function signed [23:0] sat24;
        input signed [29:0] v;
        begin
            if (v > 30'sd8388607)       sat24 = 24'sh7FFFFF;
            else if (v < -30'sd8388608) sat24 = 24'sh800000;
            else                        sat24 = v[23:0];
        end
    endfunction

    function signed [15:0] sat16;
        input signed [16:0] v;
        begin
            if (v > 17'sd32767)       sat16 = 16'sh7FFF;
            else if (v < -17'sd32768) sat16 = 16'sh8000;
            else                      sat16 = v[15:0];
        end
    endfunction

    wire signed [43:0] acc_ff_sum  = acc_q + {{4{prod_q[39]}}, prod_q};
    wire signed [43:0] acc_scaled  = acc_q >>> 14;
    wire signed [24:0] yrnd_sum    = {ynew_q[23], ynew_q} + 25'sd128;
    wire signed [16:0] yrnd        = yrnd_sum[24:8];
    wire signed [15:0] outv        = sat16(yrnd);

    wire [AX_W:0]  ax_last_val  = AXES[AX_W:0]  - {{AX_W{1'b0}}, 1'b1};
    wire [SEC_W:0] sec_last_val = NSEC[SEC_W:0] - {{SEC_W{1'b0}}, 1'b1};
    wire           last_sec     = ({1'b0, sec_q} == sec_last_val);
    wire           last_ax      = ({1'b0, ax_q}  == ax_last_val);

    wire signed [15:0] cf_cur_w   = cf_slot_ok ? cf_q[cf_idx_w] : 16'sd0;
    wire signed [15:0] cf_wr_word = merge16(cf_cur_w, reg_wdata[15:0], reg_wstrb[1:0]);
    wire signed [15:0] out_rd_w   = out_slot_ok ? out_q[out_idx_w] : 16'sd0;

    wire _unused_ok = &{1'b0, reg_rd, reg_addr[1:0], reg_wdata[31:16], reg_wstrb[3:2],
                        cf_flat_idx, acc_scaled[43:30], yrnd_sum[7:0]};

    //==========================================================================
    // Control FSM & async-reset registers
    //==========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st_q        <= S_IDLE;
            ax_q        <= {AX_W{1'b0}};
            sec_q       <= {SEC_W{1'b0}};
            set_q       <= {SET_W{1'b0}};
            step_q      <= 3'd0;
            ph_q        <= 2'd0;
            en_q        <= 1'b0;
            ovr_q       <= 1'b0;
            samples_q   <= 16'd0;
            overrun_q   <= 16'd0;
            init_q      <= {AXES{1'b1}};
            out_valid_o <= 1'b0;
            for (i = 0; i < NSET*5; i = i + 1)
                cf_q[i] <= ((i % 5) == 0) ? 16'sh4000 : 16'sh0000;
            for (i = 0; i < AXES; i = i + 1)
                out_q[i] <= 16'sd0;
        end else begin
            out_valid_o <= 1'b0;

            // ---------------- register writes ----------------
            if (reg_wr) begin
                if (widx == 10'd0 && reg_wstrb[0]) begin
                    en_q <= reg_wdata[0];
                    if (!reg_wdata[0]) init_q <= {AXES{1'b1}};
                end
                if (widx == 10'd1 && reg_wstrb[0] && reg_wdata[1]) ovr_q <= 1'b0;
                if ((st_q == S_IDLE) && cf_slot_ok) begin
                    cf_q[cf_idx_w] <= cf_wr_word;
                end
            end

            // ---------------- sample processing FSM ----------------
            case (st_q)
                S_IDLE: begin
                    if (in_valid_i) begin
                        if (!en_q) begin
                            for (i = 0; i < AXES; i = i + 1) out_q[i] <= in_data_i[i*16 +: 16];
                            init_q      <= {AXES{1'b1}};
                            out_valid_o <= 1'b1;
                        end else begin
                            ax_q  <= {AX_W{1'b0}};
                            sec_q <= {SEC_W{1'b0}};
                            set_q <= {SET_W{1'b0}};
                            st_q  <= S_LOAD;
                        end
                    end
                end

                S_LOAD: begin
                    step_q <= 3'd0;
                    ph_q   <= 2'd0;
                    st_q   <= S_MAC;
                end

                S_MAC: begin
                    case (ph_q)
                        2'd0:    ph_q <= 2'd1;
                        2'd1:    ph_q <= 2'd2;
                        default: begin
                            ph_q <= 2'd0;
                            if (step_q == 3'd4) st_q <= S_SAT;
                            else                step_q <= step_q + 3'd1;
                        end
                    endcase
                end

                S_SAT: begin
                    st_q <= S_NEXT;
                end

                S_NEXT: begin
                    if (last_sec) begin
                        out_q[ax_q]  <= outv;
                        init_q[ax_q] <= 1'b0;
                        if (last_ax) begin
                            st_q <= S_DONE;
                        end else begin
                            ax_q  <= ax_q  + AX_ONE;
                            sec_q <= {SEC_W{1'b0}};
                            set_q <= set_q + SET_ONE;
                            st_q  <= S_LOAD;
                        end
                    end else begin
                        sec_q <= sec_q + SEC_ONE;
                        set_q <= set_q + SET_ONE;
                        st_q  <= S_LOAD;
                    end
                end

                S_DONE: begin
                    out_valid_o <= 1'b1;
                    samples_q   <= samples_q + 16'd1;
                    st_q        <= S_IDLE;
                end

                default: st_q <= S_IDLE;
            endcase

            // Drop sample arriving while busy
            if (in_valid_i && (st_q != S_IDLE)) begin
                overrun_q <= overrun_q + 16'd1;
                ovr_q     <= 1'b1;
            end
        end
    end

    //==========================================================================
    // Non-reset datapath (reduces ASIC async-reset tree fanout significantly)
    //==========================================================================
    wire [AX_W-1:0] next_ax = ax_q + AX_ONE;

    always @(posedge clk) begin
        case (st_q)
            S_IDLE: begin
                if (in_valid_i && en_q) begin
                    for (i_dp = 0; i_dp < AXES; i_dp = i_dp + 1) meas_q[i_dp] <= in_data_i[i_dp*16 +: 16];
                    xin_q <= in_data_i[15:0];
                end
            end

            S_LOAD: begin
                if (init_q[ax_q]) begin
                    x1e_q <= xin_q;
                    x2e_q <= xin_q;
                    y1e_q <= {xin_q, 8'd0};
                    y2e_q <= {xin_q, 8'd0};
                end else begin
                    x1e_q <= x1_q[set_q];
                    x2e_q <= x2_q[set_q];
                    y1e_q <= y1_q[set_q];
                    y2e_q <= y2_q[set_q];
                end
                acc_q <= 44'sd0;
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
                        if (step_q < 3'd2)      acc_q <= acc_ff_sum;
                        else if (step_q == 3'd2) acc_q <= {acc_ff_sum[35:0], 8'd0};
                        else                    acc_q <= acc_q - {{4{prod_q[39]}}, prod_q};
                    end
                endcase
            end

            S_SAT: begin
                ynew_q <= sat24(acc_scaled[29:0]);
            end

            S_NEXT: begin
                x2_q[set_q] <= x1e_q;
                x1_q[set_q] <= xin_q;
                y2_q[set_q] <= y1e_q;
                y1_q[set_q] <= ynew_q;
                if (last_sec && !last_ax) xin_q <= meas_q[next_ax];
                else if (!last_sec)       xin_q <= outv;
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

    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;
        if (cf_slot_ok) begin
            reg_rdata = {{16{cf_cur_w[15]}}, cf_cur_w};
        end else if (out_slot_ok) begin
            reg_rdata = {{16{out_rd_w[15]}}, out_rd_w};
            reg_err   = reg_pwrite;
        end else begin
            case (widx)
                10'd0: reg_rdata = {31'd0, en_q};
                10'd1: reg_rdata = {30'd0, ovr_q, busy_o};
                10'd2: begin reg_rdata = {16'd0, samples_q};              reg_err = reg_pwrite; end
                10'd3: begin reg_rdata = {16'd0, overrun_q};              reg_err = reg_pwrite; end
                10'd4: begin reg_rdata = {8'd0, INFO_NS, INFO_AX, VERSION}; reg_err = reg_pwrite; end
                default: reg_err = 1'b1;
            endcase
        end
    end

endmodule
