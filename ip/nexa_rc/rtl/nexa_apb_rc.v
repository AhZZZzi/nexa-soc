//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_apb_rc.v
//  Module      : nexa_apb_rc
//  Description : RC receiver input (APB slot NEXA_APB_RC = 14, base 0x4000_E000).
//                Decodes SBUS (100 kbaud, 8E2, inverted) or PPM-sum from ONE
//                pin into NCH channels, publishes a frame only when it is
//                complete and valid, and gives the failsafe block what it needs
//                without any CPU help: alive pulse, link state, arm switch and
//                "throttle low" levels.
//                Technology-neutral IEEE 1364-2001 Verilog, parameterised, no
//                vendor primitives, no latches, no gated clocks, registered
//                outputs, the pin goes through nexa_cdc_sync.
//  Clock/Reset : clk / rst_n (async assert, active-low, sync release outside).
//                rc_in_i is asynchronous. tick_ms_i (MS_EXT = 1) must be a
//                synchronous one-clock pulse.
//  Version     : 1.0
//
//  Channel value: SBUS = raw 11 bit (about 172..1811, centre 992)
//                 PPM  = interval between two rising edges in us (about 1000..2000)
//  Reset state is SAFE: EN = 0, rc_valid_o = 0, rc_failsafe_o = 1, arm = 0,
//  thr_low = 0, no alive pulse.
//
//  Area / layout levers (parameters, all removed at elaboration):
//    SBUS_EN / PPM_EN  drop a decoder (and the buffer width it alone needs)
//    NCH               channels kept, 1..16 (each costs 2*CH_W flops)
//    CH_W              channel width, 11..16 (12 gives PPM up to 4095 us)
//    AGE_W             link-age counter + TIMEOUT register width, 6..16
//    HAS_DIAG = 0      no FRAMES / ERRORS counters and no ERRSEEN flag
//                      (2*CNT_W + 1 flops)
//    HAS_SW   = 0      no arm / throttle-low decode (about 2*CH_W + 2*IW + 2*CH_W
//                      + 8 flops); rc_arm_o = rc_thr_low_o = 0
//    BAUD_REG = 1      BAUD_DIV is a register (BAUD_W flops); 0 = constant
//    MS_EXT   = 1      1 ms pulse from tick_ms_i (e.g. timer tc_o): -10 flops
//    APB_LIGHT = 1     combinational PRDATA / PSLVERR, no nexa_apb_regif: -33
//                      flops (the read path then runs inside the APB access phase)
//    RD16      = 1     every read value fits [15:0]: the 16 upper prdata flops of the
//                      regif become constant 0 and are removed by synthesis (ID moves
//                      to its own register, CAP / CAP2 / VERSION lose their upper bits)
//    TH_W      < CH_W  arm / throttle thresholds compare only the TH_W high bits of the
//                      channel (threshold registers hold threshold >> (CH_W - TH_W))
//    SYNC_REG  = 0     PPM sync gap fixed at 2**SYNC_POW us: no register, no variable
//                      comparator (SYNC_MIN_US reads the constant, writes are ignored)
//    PPM_SHIFT = n     PPM channel = us >> n, so CH_W = 11 holds PPM up to 4095 us and
//                      both decoders share 11 bit channels
//    Preset "compact": RD16=1 TH_W=8 SYNC_REG=0 CH_W=11 PPM_SHIFT=1  (about -13 % flops)
//  Flops that carry data (work buffer, channel registers) have no reset: they are
//  fully written before they are used, and every read of them is gated by SEEN.
//
//  Shared hardware: ONE interval timer serves both decoders (SBUS: silence since
//  the last byte, PPM: time since the last edge) and ONE work buffer is shifted
//  (SBUS) or indexed (PPM). A good frame is copied to the channel registers in one
//  clock, so software and rc_data_o never see a half-updated frame.
//
//  Register map (byte offsets, 32-bit, word aligned):
//   0x000 CTRL      RW   [0] EN  [1] MODE (0 SBUS, 1 PPM)  [2] INV  [3] CLR (W1, reads 0)
//                        INV = 1 (reset): SBUS wire polarity / PPM pulse = high, rising edge
//                        INV = 0: non-inverted UART line / PPM falling edge of the pin
//                        CLR clears FRAMES, ERRORS, NEW, ERRSEEN
//   0x004 STATUS    RO/W1C [0] FRESH  [1] FAILSAFE  [2] SBUS frame-lost  [3] SBUS ch17
//                        [4] SBUS ch18  [5] NEW (W1C)  [6] ERRSEEN (W1C)
//                        [7] ARM  [8] THR_LOW   (live levels of rc_arm_o / rc_thr_low_o)
//   0x008 FRAMES    RO   good frames, saturating, CNT_W bit          (RAZ if HAS_DIAG = 0)
//   0x00C ERRORS    RO   bad frames, saturating, CNT_W bit           (RAZ if HAS_DIAG = 0)
//   0x010 AGE_MS    RO   ms since the last good frame, saturating
//   0x014 TIMEOUT_MS RW  link-lost timeout in ms (reset TOUT_RST)
//   0x018 BAUD_DIV  RW   clocks per SBUS bit (reads the constant, writes ignored, if BAUD_REG = 0)
//   0x01C SYNC_MIN_US RW PPM sync gap threshold in us (reset SYNC_RST)  (RAZ/WI if PPM_EN = 0)
//   0x020 SW_CTRL   RW   [IW-1:0] ARM_CH  [4] ARM_INV  [8+IW-1:8] THR_CH  [12] THR_INV
//                        (RAZ/WI if HAS_SW = 0)
//   0x024 ARM_TH    RW   [TH_W-1:0] arm = (CH[ARM_CH] >= ARM_TH) ^ ARM_INV
//   0x028 THR_TH    RW   [TH_W-1:0] thr_low = (CH[THR_CH] < THR_TH) ^ THR_INV
//   0x040 + 4c CH[c] RO  channel c, c < NCH (reads 0 until the first good frame)
//   0xF00 CAP       RO   [7:0] NCH  [15:8] CH_W  [31:16] 0x5243 ("RC"; 0 when RD16 = 1)
//   0xF04 CAP2      RO   [7:0] AGE_W [15:8] CNT_W [16] SBUS_EN [17] PPM_EN [18] HAS_DIAG
//                        [19] HAS_SW [20] BAUD_REG [21] MS_EXT [22] APB_LIGHT (bits 22:16 are 0 when RD16 = 1)
//   0xF08 VERSION   RO   0x0001_0000 (RD16 = 1: 0x0000_0100)
//   0xF0C ID        RO   [15:0] 0x5243
//   0xF10 CAP3      RO   [6:0] SBUS PPM DIAG SW BAUD_REG MS_EXT APB_LIGHT  [7] RD16  [8] SYNC_REG
//                        [10:9] PPM_SHIFT  [15:11] TH_W (after clamp to CH_W)
//
//  Outputs (all flops):
//    rc_valid_o      FRESH: a good frame arrived less than TIMEOUT_MS ago
//    rc_failsafe_o   1 when not FRESH, or the SBUS receiver sets its failsafe flag
//    rc_frame_o      one-clock pulse per good frame (-> failsafe alive_i[i])
//    rc_arm_o        arm switch level (-> failsafe rc_arm_i)
//    rc_thr_low_o    throttle low level (-> failsafe thr_low_i)
//    rc_data_o       {ch NCH-1 .. ch 0}, CH_W bit each; undefined until the first
//                    good frame, qualify it with rc_valid_o / the failsafe block
//  rc_arm_o / rc_thr_low_o are 0 until the first good frame and HOLD their last
//  value when the link is lost (the failsafe heartbeat decides what a lost link
//  means; a 30 ms glitch must not disarm the vehicle).
//
//  Notes       : - Byte strobes honoured on RW registers. PSLVERR: write to a RO
//                  register, unmapped or unaligned address. Registers of a removed
//                  feature are RAZ/WI without error (read CAP2 to see what exists).
//                - Change MODE / INV with EN = 0; changing them while running makes
//                  the decoders resynchronise and may count one error.
//                - SBUS BAUD_DIV must be >= 4. The 1 us tick is round(CLK_HZ/1e6)
//                  clocks: for a clock that is not a whole number of MHz the PPM
//                  values are off by up to 1 part in (2 * CLK_MHZ).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_apb_rc #(
    parameter CLK_HZ      = 50000000,     // system clock in Hz
    parameter NCH         = 8,            // channels, 1..16
    parameter CH_W        = 12,           // channel width, 11..16
    parameter AGE_W       = 10,           // age / timeout width, 6..16
    parameter CNT_W       = 8,            // FRAMES / ERRORS width, 4..16
    parameter SBUS_EN     = 1,
    parameter PPM_EN      = 1,
    parameter HAS_DIAG    = 1,
    parameter HAS_SW      = 1,
    parameter BAUD_REG    = 0,
    parameter MS_EXT      = 0,
    parameter APB_LIGHT   = 0,
    parameter SYNC_STAGES = 2,            // >= 2
    parameter TOUT_RST    = 100,          // ms
    parameter SYNC_RST    = 3000,         // us (needs CH_W + PPM_SHIFT >= 12)
    parameter TH_W        = 16,           // arm / throttle threshold width (clamped to CH_W)
    parameter PPM_SHIFT   = 0,            // PPM channel = interval in us >> PPM_SHIFT (0..2)
    parameter SYNC_REG    = 1,            // 0 = PPM sync gap fixed at 2**SYNC_POW us, no register
    parameter SYNC_POW    = 11,           // used when SYNC_REG = 0
    parameter RD16        = 0             // 1 = every read value fits [15:0] (frees 16 prdata flops)
) (
    input  wire                 clk,
    input  wire                 rst_n,

    // ---------------- APB slave ----------------
    input  wire                 psel,
    input  wire                 penable,
    input  wire                 pwrite,
    input  wire [11:0]          paddr,
    input  wire [31:0]          pwdata,
    input  wire [3:0]           pstrb,
    output wire [31:0]          prdata,
    output wire                 pready,
    output wire                 pslverr,

    // ---------------- RC pin (asynchronous) and optional shared tick ----------------
    input  wire                 rc_in_i,
    input  wire                 tick_ms_i,        // MS_EXT = 1: 1 ms pulse, else tie 0

    // ---------------- to the rest of the SoC ----------------
    output wire                 rc_valid_o,
    output wire                 rc_failsafe_o,
    output wire                 rc_frame_o,
    output wire                 rc_arm_o,
    output wire                 rc_thr_low_o,
    output wire [NCH*CH_W-1:0]  rc_data_o
);

    //--------------------------------------------------------------------------
    // constants
    //--------------------------------------------------------------------------
    function integer clog2;
        input integer v;
        integer n;
        begin
            clog2 = 0;
            for (n = 1; n < v; n = n * 2) clog2 = clog2 + 1;
        end
    endfunction

    localparam [31:0] US_DIV32   = (CLK_HZ + 500000) / 1000000;  // clocks per us
    localparam [31:0] BAUD_DIV32 = (CLK_HZ + 50000) / 100000;    // clocks per SBUS bit
    localparam integer US_DIV    = (CLK_HZ + 500000) / 1000000;
    localparam integer BAUD_DIV  = (CLK_HZ + 50000) / 100000;
    localparam integer BAUD_W    = clog2(BAUD_DIV + 1) + ((BAUD_REG != 0) ? 1 : 0);
    localparam integer DBYTES    = (NCH * 11 + 7) / 8;           // SBUS data bytes kept
    localparam integer W_SB      = DBYTES * 8;
    localparam integer W_PP      = NCH * CH_W;
    localparam integer WORK_W    = (W_SB > W_PP) ? W_SB : W_PP;
    localparam integer IW        = (NCH > 1) ? clog2(NCH) : 1;   // switch channel index

    localparam [0:0] HAS_SB = (SBUS_EN != 0);
    localparam [0:0] HAS_PP = (PPM_EN  != 0);

    localparam integer PSH       = HAS_PP ? PPM_SHIFT : 0;       // PPM resolution shift
    localparam integer TIME_W    = CH_W + PSH;                   // interval timer width (us)
    localparam integer TW        = (TH_W > CH_W) ? CH_W : TH_W;  // threshold width
    localparam integer SPW       = (SYNC_POW < TIME_W) ? SYNC_POW : (TIME_W - 1);

    localparam [31:0] NCH32  = NCH;
    localparam [31:0] CHW32  = CH_W;
    localparam [31:0] AGEW32 = AGE_W;
    localparam [31:0] CNTW32 = CNT_W;
    localparam [31:0] TW32   = TW;
    localparam [31:0] PSH32  = PSH;
    localparam [31:0] TOUT32 = TOUT_RST;
    localparam [31:0] SYNC32 = SYNC_RST;
    localparam [31:0] GAP32  = 32'd1000;
    localparam [31:0] GLT32  = 32'd200;

    localparam [BAUD_W-1:0]  BAUD_C   = BAUD_DIV32[BAUD_W-1:0];
    localparam [TIME_W-1:0]  GAP_V    = GAP32[TIME_W-1:0];        // SBUS: silence that starts a frame (us)
    localparam [TIME_W-1:0]  GLITCH_V = GLT32[TIME_W-1:0];        // PPM: shortest accepted interval (us)
    localparam [AGE_W-1:0]   TOUT_V   = TOUT32[AGE_W-1:0];
    localparam [TIME_W-1:0]  SYNC_V   = SYNC32[TIME_W-1:0];
    localparam [7:0]         NCH_B    = NCH32[7:0];
    localparam [7:0]         CHW_B    = CHW32[7:0];
    localparam [7:0]         AGEW_B   = AGEW32[7:0];
    localparam [7:0]         CNTW_B   = CNTW32[7:0];
    localparam [4:0]         TW_B     = TW32[4:0];
    localparam [1:0]         PSH_B    = PSH32[1:0];

`ifndef SYNTHESIS
    initial begin
        if (NCH < 1 || NCH > 16)            $display("nexa_apb_rc: NCH must be 1..16");
        if (CH_W < 11 || CH_W > 16)         $display("nexa_apb_rc: CH_W must be 11..16");
        if (AGE_W < 6 || AGE_W > 16)        $display("nexa_apb_rc: AGE_W must be 6..16");
        if (CNT_W < 4 || CNT_W > 16)        $display("nexa_apb_rc: CNT_W must be 4..16");
        if (SYNC_STAGES < 2)                $display("nexa_apb_rc: SYNC_STAGES must be >= 2");
        if (US_DIV < 1)                     $display("nexa_apb_rc: CLK_HZ must be >= 500000");
        if (HAS_PP && TIME_W < 12 && SYNC_REG != 0) $display("nexa_apb_rc: PPM needs CH_W + PPM_SHIFT >= 12 (SYNC_RST = 3000 us)");
        if (PPM_SHIFT < 0 || PPM_SHIFT > 2) $display("nexa_apb_rc: PPM_SHIFT must be 0..2");
        if (TH_W < 4)                       $display("nexa_apb_rc: TH_W must be >= 4");
        if (HAS_PP && SYNC_REG == 0 && SYNC_POW >= TIME_W) $display("nexa_apb_rc: SYNC_POW must be < CH_W + PPM_SHIFT");
        if (RD16 != 0 && TIME_W > 16)       $display("nexa_apb_rc: RD16 = 1 needs CH_W + PPM_SHIFT <= 16");
        if (!HAS_SB && !HAS_PP)             $display("nexa_apb_rc: SBUS_EN and PPM_EN are both 0");
        if (TOUT_RST >= (1 << AGE_W))       $display("nexa_apb_rc: TOUT_RST does not fit AGE_W");
        if (HAS_PP && SYNC_REG != 0 && SYNC_RST >= (1 << TIME_W)) $display("nexa_apb_rc: SYNC_RST does not fit CH_W + PPM_SHIFT");
    end
`endif

    //--------------------------------------------------------------------------
    // APB front-end (zero wait state)
    //--------------------------------------------------------------------------
    wire        reg_wr, reg_rd, reg_pwrite;
    wire [11:0] reg_addr;
    wire [31:0] reg_wdata;
    wire [3:0]  reg_wstrb;
    reg  [31:0] reg_rdata;
    reg         reg_err;

    generate
        if (APB_LIGHT != 0) begin : g_apb_light
            assign reg_wr     = psel & penable &  pwrite;
            assign reg_rd     = psel & penable & ~pwrite;
            assign reg_pwrite = pwrite;
            assign reg_addr   = paddr;
            assign reg_wdata  = pwdata;
            assign reg_wstrb  = pstrb;
            assign prdata     = reg_rdata;
            assign pready     = 1'b1;
            assign pslverr    = reg_err & psel & penable;
        end else begin : g_apb_regif
            nexa_apb_regif #(.ADDR_W(12), .DATA_W(32)) u_regif (
                .clk(clk), .rst_n(rst_n),
                .psel(psel), .penable(penable), .pwrite(pwrite),
                .paddr(paddr), .pwdata(pwdata), .pstrb(pstrb),
                .prdata(prdata), .pready(pready), .pslverr(pslverr),
                .reg_wr(reg_wr), .reg_rd(reg_rd), .reg_pwrite(reg_pwrite),
                .reg_addr(reg_addr), .reg_wdata(reg_wdata), .reg_wstrb(reg_wstrb),
                .reg_rdata(reg_rdata), .reg_err(reg_err)
            );
        end
    endgenerate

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

    //--------------------------------------------------------------------------
    // configuration state
    //--------------------------------------------------------------------------
    reg                en_q, mode_q, inv_q;
    reg [AGE_W-1:0]    tout_q;
    reg [BAUD_W-1:0]   div_q;
    reg [TIME_W-1:0]   sync_q;
    reg [IW-1:0]       ach_q, tch_q;
    reg                ainv_q, tinv_q;
    reg [TW-1:0]       ath_q, tth_q;

    wire sb_act = HAS_SB & en_q & (!HAS_PP | !mode_q);
    wire pp_act = HAS_PP & en_q & (!HAS_SB |  mode_q);
    wire use_sb = (!HAS_PP) ? 1'b1 : ((!HAS_SB) ? 1'b0 : ~mode_q);

    //--------------------------------------------------------------------------
    // time base
    //--------------------------------------------------------------------------
    wire us_tick, ms_tick;

    nexa_rc_tick #(.US_DIV(US_DIV), .MS_EXT(MS_EXT)) u_tick (
        .clk(clk), .rst_n(rst_n), .ms_i(tick_ms_i),
        .us_tick_o(us_tick), .ms_tick_o(ms_tick)
    );

    //--------------------------------------------------------------------------
    // pin: polarity gate, synchroniser. After the gate the idle level is 0.
    //   line_a = 1 : SBUS start bit / PPM pulse (rising edge = boundary)
    //--------------------------------------------------------------------------
    wire pin_x = rc_in_i ^ ~inv_q;
    wire line_a;

    nexa_cdc_sync #(.WIDTH(1), .STAGES(SYNC_STAGES)) u_sync (
        .clk(clk), .rst_n(rst_n), .d_i(pin_x), .q_o(line_a)
    );

    //--------------------------------------------------------------------------
    // shared interval timer (us) and its registered flags
    //--------------------------------------------------------------------------
    wire sb_clr, sb_we, sb_commit, sb_err;
    wire [7:0] sb_byte;
    wire [3:0] sb_flg;
    wire pp_clr, pp_we, pp_commit, pp_err;
    wire [4:0] pp_idx;

    reg  [TIME_W-1:0] tmr_q;
    reg               gap_q, long_q, ok_q;

    // PPM sync gap: register compare, or a fixed 2**SPW us (OR of the high bits, no comparator)
    wire long_w = (SYNC_REG != 0) ? (tmr_q >= sync_q) : (|tmr_q[TIME_W-1:SPW]);

    localparam [TIME_W-1:0] TIME_ONE = {{(TIME_W-1){1'b0}}, 1'b1};
    wire tmr_clr = sb_clr | pp_clr | ~(sb_act | pp_act);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tmr_q  <= {TIME_W{1'b0}};
            gap_q  <= 1'b0;
            long_q <= 1'b0;
            ok_q   <= 1'b0;
        end else begin
            if (tmr_clr)                    tmr_q <= {TIME_W{1'b0}};
            else if (us_tick && ~&tmr_q)    tmr_q <= tmr_q + TIME_ONE;
            gap_q  <= (tmr_q >= GAP_V);
            long_q <= long_w;
            ok_q   <= (tmr_q >= GLITCH_V);
        end
    end

    //--------------------------------------------------------------------------
    // decoders
    //--------------------------------------------------------------------------
    wire [BAUD_W-1:0] div_w = (BAUD_REG != 0) ? div_q : BAUD_C;

    generate
        if (HAS_SB) begin : g_sbus
            nexa_rc_sbus #(.BAUD_W(BAUD_W), .DBYTES(DBYTES)) u_sbus (
                .clk(clk), .rst_n(rst_n), .en_i(sb_act),
                .rxs_i(~line_a), .div_i(div_w), .gap_i(gap_q),
                .tmr_clr_o(sb_clr), .we_o(sb_we), .byte_o(sb_byte),
                .commit_o(sb_commit), .err_o(sb_err), .flg_o(sb_flg)
            );
        end else begin : g_no_sbus
            assign sb_clr = 1'b0;  assign sb_we = 1'b0;  assign sb_byte = 8'd0;
            assign sb_commit = 1'b0;  assign sb_err = 1'b0;  assign sb_flg = 4'd0;
        end

        if (HAS_PP) begin : g_ppm
            nexa_rc_ppm #(.NCH(NCH)) u_ppm (
                .clk(clk), .rst_n(rst_n), .en_i(pp_act),
                .line_i(line_a), .long_i(long_q), .ok_i(ok_q),
                .tmr_clr_o(pp_clr), .we_o(pp_we), .idx_o(pp_idx),
                .commit_o(pp_commit), .err_o(pp_err)
            );
        end else begin : g_no_ppm
            assign pp_clr = 1'b0;  assign pp_we = 1'b0;  assign pp_idx = 5'd0;
            assign pp_commit = 1'b0;  assign pp_err = 1'b0;
        end
    endgenerate

    //--------------------------------------------------------------------------
    // work buffer (shared) and channel registers. No reset: always written first.
    //--------------------------------------------------------------------------
    reg [WORK_W-1:0] work_q;
    reg [CH_W-1:0]   ch_q [0:NCH-1];
    integer          i;

    wire commit = sb_commit | pp_commit;
    wire err_ev = sb_err | pp_err;

    // PPM write: one decoded enable per channel (constant part-selects), so there is
    // no index multiplier (pp_idx * CH_W) in front of the work-buffer enables.
    integer w;
    always @(posedge clk) begin
        if (sb_we) begin
            work_q[W_SB-1:0] <= {sb_byte, work_q[W_SB-1:8]};
        end else if (pp_we) begin
            for (w = 0; w < NCH; w = w + 1)
                if (pp_idx == w[4:0]) work_q[w*CH_W +: CH_W] <= tmr_q[PSH +: CH_W];
        end
    end

    generate
        if (CH_W > 11) begin : g_ch_pad
            always @(posedge clk) begin
                if (commit) begin
                    for (i = 0; i < NCH; i = i + 1)
                        ch_q[i] <= use_sb ? {{(CH_W-11){1'b0}}, work_q[i*11 +: 11]}
                                          : work_q[i*CH_W +: CH_W];
                end
            end
        end else begin : g_ch_exact
            always @(posedge clk) begin
                if (commit) begin
                    for (i = 0; i < NCH; i = i + 1)
                        ch_q[i] <= use_sb ? work_q[i*11 +: 11] : work_q[i*CH_W +: CH_W];
                end
            end
        end
    endgenerate

    genvar g;
    generate
        for (g = 0; g < NCH; g = g + 1) begin : g_out
            assign rc_data_o[g*CH_W +: CH_W] = ch_q[g];
        end
    endgenerate

    //--------------------------------------------------------------------------
    // status, counters, outputs
    //--------------------------------------------------------------------------
    reg                seen_q, seen_d1_q, new_q, errs_q;
    reg [3:0]          flags_q;
    reg [AGE_W-1:0]    age_q;
    reg [CNT_W-1:0]    frames_q, errc_q;
    reg                alive_q, fresh_q, fs_q;
    reg                arm_q, thr_q;

    localparam [AGE_W-1:0] AGE_ONE = {{(AGE_W-1){1'b0}}, 1'b1};
    localparam [CNT_W-1:0] CNT_ONE = {{(CNT_W-1){1'b0}}, 1'b1};

    // register decode (shared by read and write)
    localparam [9:0] W_CTRL = 10'h000, W_STAT = 10'h001, W_FRM  = 10'h002, W_ERR  = 10'h003,
                     W_AGE  = 10'h004, W_TOUT = 10'h005, W_BAUD = 10'h006, W_SYNC = 10'h007,
                     W_SWC  = 10'h008, W_ATH  = 10'h009, W_TTH  = 10'h00A, W_CH0  = 10'h010,
                     W_CAP  = 10'h3C0, W_CAP2 = 10'h3C1, W_VER  = 10'h3C2, W_ID   = 10'h3C3,
                     W_CAP3 = 10'h3C4;

    wire [9:0] widx    = reg_addr[11:2];
    wire       aligned = ~|reg_addr[1:0];

    wire s_ctrl = aligned & (widx == W_CTRL);
    wire s_stat = aligned & (widx == W_STAT);
    wire s_frm  = aligned & (widx == W_FRM);
    wire s_errc = aligned & (widx == W_ERR);
    wire s_age  = aligned & (widx == W_AGE);
    wire s_tout = aligned & (widx == W_TOUT);
    wire s_baud = aligned & (widx == W_BAUD);
    wire s_sync = aligned & (widx == W_SYNC);
    wire s_swc  = aligned & (widx == W_SWC);
    wire s_ath  = aligned & (widx == W_ATH);
    wire s_tth  = aligned & (widx == W_TTH);
    wire s_cap  = aligned & (widx == W_CAP);
    wire s_cap2 = aligned & (widx == W_CAP2);
    wire s_ver  = aligned & (widx == W_VER);
    wire s_id   = aligned & (widx == W_ID);
    wire s_cap3 = aligned & (widx == W_CAP3);

    wire [NCH-1:0] s_ch;
    generate
        for (g = 0; g < NCH; g = g + 1) begin : g_sch
            assign s_ch[g] = aligned & (widx == (W_CH0 + g[9:0]));
        end
    endgenerate

    wire [31:0] wr32_tout = merge({{(32-AGE_W){1'b0}}, tout_q}, reg_wdata, reg_wstrb);
    wire [31:0] wr32_baud = merge({{(32-BAUD_W){1'b0}}, div_q},  reg_wdata, reg_wstrb);
    wire [31:0] wr32_sync = merge({{(32-TIME_W){1'b0}}, sync_q}, reg_wdata, reg_wstrb);
    wire [31:0] wr32_ath  = merge({{(32-TW){1'b0}},     ath_q},  reg_wdata, reg_wstrb);
    wire [31:0] wr32_tth  = merge({{(32-TW){1'b0}},     tth_q},  reg_wdata, reg_wstrb);

    //--------------------------------------------------------------------------
    // status / counter / config registers
    //--------------------------------------------------------------------------
    wire             link_ok  = en_q & seen_q & (age_q < tout_q);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            en_q     <= 1'b0;
            mode_q   <= 1'b0;
            inv_q    <= 1'b1;
            tout_q   <= TOUT_V;
            div_q    <= BAUD_C;
            sync_q   <= SYNC_V;
            ach_q    <= {IW{1'b0}};
            tch_q    <= {IW{1'b0}};
            ainv_q   <= 1'b0;
            tinv_q   <= 1'b0;
            ath_q    <= {TW{1'b0}};
            tth_q    <= {TW{1'b0}};
            seen_q    <= 1'b0;
            seen_d1_q <= 1'b0;
            new_q     <= 1'b0;
            errs_q   <= 1'b0;
            flags_q  <= 4'd0;
            age_q    <= {AGE_W{1'b0}};
            frames_q <= {CNT_W{1'b0}};
            errc_q   <= {CNT_W{1'b0}};
            alive_q  <= 1'b0;
            fresh_q  <= 1'b0;
            fs_q     <= 1'b1;
        end else begin
            alive_q <= 1'b0;
            fresh_q <= link_ok;
            fs_q    <= ~link_ok | flags_q[3];

            // ---------------- events ----------------
            if (!en_q) begin
                seen_q    <= 1'b0;
                seen_d1_q <= 1'b0;
                age_q     <= {AGE_W{1'b0}};
                flags_q   <= 4'd0;
                new_q     <= 1'b0;
            end else begin
                seen_d1_q <= seen_q;
                if (ms_tick && ~&age_q) age_q <= age_q + AGE_ONE;
                if (HAS_DIAG != 0 && err_ev) begin
                    errs_q <= 1'b1;
                    if (~&errc_q) errc_q <= errc_q + CNT_ONE;
                end
                if (commit) begin
                    seen_q  <= 1'b1;
                    age_q   <= {AGE_W{1'b0}};
                    new_q   <= 1'b1;
                    alive_q <= 1'b1;
                    flags_q <= use_sb ? sb_flg : 4'd0;
                    if (HAS_DIAG != 0 && ~&frames_q) frames_q <= frames_q + CNT_ONE;
                end
            end

            // ---------------- register writes (they win over events) ----------------
            if (reg_wr) begin
                if (s_ctrl && reg_wstrb[0]) begin
                    en_q   <= reg_wdata[0];
                    mode_q <= reg_wdata[1];
                    inv_q  <= reg_wdata[2];
                    if (reg_wdata[3]) begin
                        frames_q <= {CNT_W{1'b0}};
                        errc_q   <= {CNT_W{1'b0}};
                        new_q    <= 1'b0;
                        errs_q   <= 1'b0;
                    end
                end
                if (s_stat && reg_wstrb[0]) begin
                    if (reg_wdata[5]) new_q  <= 1'b0;
                    if (reg_wdata[6]) errs_q <= 1'b0;
                end
                if (s_tout)
                    tout_q <= wr32_tout[AGE_W-1:0];
                if (s_baud && BAUD_REG != 0)
                    div_q  <= wr32_baud[BAUD_W-1:0];
                if (s_sync && HAS_PP && SYNC_REG != 0)
                    sync_q <= wr32_sync[TIME_W-1:0];
                if (s_swc && HAS_SW != 0) begin
                    if (reg_wstrb[0]) begin
                        ach_q  <= reg_wdata[IW-1:0];
                        ainv_q <= reg_wdata[4];
                    end
                    if (reg_wstrb[1]) begin
                        tch_q  <= reg_wdata[8+IW-1:8];
                        tinv_q <= reg_wdata[12];
                    end
                end
                if (s_ath && HAS_SW != 0)
                    ath_q <= wr32_ath[TW-1:0];
                if (s_tth && HAS_SW != 0)
                    tth_q <= wr32_tth[TW-1:0];
            end
        end
    end

    assign rc_valid_o    = fresh_q;
    assign rc_failsafe_o = fs_q;
    assign rc_frame_o    = alive_q;

    //--------------------------------------------------------------------------
    // arm / throttle-low decode. ONE channel mux + ONE comparator, time-shared
    // between the two functions on alternate clocks:
    //   clock n   : sel_q   <= ch[ ph ? THR_CH : ARM_CH ]
    //   clock n+1 : ge      =  sel_q >= (ph_d ? THR_TH : ARM_TH) -> flag flop
    // Both outputs refresh every 2 clocks; every path is mux -> flop or
    // compare -> flop.
    //--------------------------------------------------------------------------
    reg             ph_q, ph_d_q;
    reg [TW-1:0]    sel_q;                                  // top TW bits of the selected channel
    reg [CH_W-1:0]  sw_mux;
    integer         k;

    wire [IW-1:0]   sw_idx = ph_q ? tch_q : ach_q;
    wire [TW-1:0]   sw_th  = ph_d_q ? tth_q : ath_q;
    wire            sw_ge  = (sel_q >= sw_th);

    always @* begin
        sw_mux = {CH_W{1'b0}};
        for (k = 0; k < NCH; k = k + 1)
            if (sw_idx == k[IW-1:0]) sw_mux = sw_mux | rc_data_o[k*CH_W +: CH_W];
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ph_q   <= 1'b0;
            ph_d_q <= 1'b0;
            arm_q  <= 1'b0;
            thr_q  <= 1'b0;
        end else if (HAS_SW != 0) begin
            ph_q   <= ~ph_q;
            ph_d_q <= ph_q;
            // Gate with seen_d1_q so sel_q is guaranteed to hold valid ch_q data
            if (ph_d_q) thr_q <= seen_q & seen_d1_q & (~sw_ge ^ tinv_q);
            else        arm_q <= seen_q & seen_d1_q & ( sw_ge ^ ainv_q);
        end
    end

    always @(posedge clk) begin
        sel_q <= sw_mux[CH_W-1 -: TW];                   // no reset, gated by seen_q downstream
    end

    assign rc_arm_o     = (HAS_SW != 0) ? arm_q : 1'b0;
    assign rc_thr_low_o = (HAS_SW != 0) ? thr_q : 1'b0;

    //--------------------------------------------------------------------------
    // register read (combinational in reg_addr / reg_pwrite; regif samples it in
    // the SETUP phase). AND-OR structure, no priority chain.
    //--------------------------------------------------------------------------
    wire [31:0] d_ctrl = {29'd0, inv_q, mode_q, en_q};
    wire [31:0] d_stat = {23'd0, rc_thr_low_o, rc_arm_o, (HAS_DIAG != 0) & errs_q, new_q,
                          flags_q[1], flags_q[0], flags_q[2], fs_q, fresh_q};
    wire [31:0] d_frm  = (HAS_DIAG != 0) ? {{(32-CNT_W){1'b0}}, frames_q} : 32'd0;
    wire [31:0] d_errc = (HAS_DIAG != 0) ? {{(32-CNT_W){1'b0}}, errc_q}   : 32'd0;
    wire [31:0] d_age  = {{(32-AGE_W){1'b0}}, age_q};
    wire [31:0] d_tout = {{(32-AGE_W){1'b0}}, tout_q};
    wire [31:0] d_baud = {{(32-BAUD_W){1'b0}}, ((BAUD_REG != 0) ? div_q : BAUD_C)};
    wire [TIME_W-1:0] sync_pow_v = {{(TIME_W-1){1'b0}}, 1'b1} << SPW;
    wire [31:0] d_sync = HAS_PP ? {{(32-TIME_W){1'b0}}, ((SYNC_REG != 0) ? sync_q : sync_pow_v)} : 32'd0;
    wire [4:0]  ach_p  = {{(5-IW){1'b0}}, ach_q};
    wire [4:0]  tch_p  = {{(5-IW){1'b0}}, tch_q};
    wire [3:0]  ach_r  = ach_p[3:0];
    wire [3:0]  tch_r  = tch_p[3:0];
    wire [31:0] d_swc  = (HAS_SW != 0) ? {19'd0, tinv_q, tch_r, 3'd0, ainv_q, ach_r} : 32'd0;
    wire [31:0] d_ath  = (HAS_SW != 0) ? {{(32-TW){1'b0}}, ath_q} : 32'd0;
    wire [31:0] d_tth  = (HAS_SW != 0) ? {{(32-TW){1'b0}}, tth_q} : 32'd0;
    wire [6:0]  feat   = {(APB_LIGHT != 0), (MS_EXT != 0), (BAUD_REG != 0), (HAS_SW != 0),
                          (HAS_DIAG != 0), HAS_PP, HAS_SB};
    wire [31:0] d_cap  = {((RD16 != 0) ? 16'h0000 : 16'h5243), CHW_B, NCH_B};
    wire [31:0] d_cap2 = {9'd0, ((RD16 != 0) ? 7'd0 : feat), CNTW_B, AGEW_B};
    wire [31:0] d_ver  = (RD16 != 0) ? 32'h0000_0100 : 32'h0001_0000;
    wire [31:0] d_id   = 32'h0000_5243;
    wire [31:0] d_cap3 = {16'd0, TW_B, PSH_B, (SYNC_REG != 0), (RD16 != 0), feat};

    wire _unused_ok = &{1'b0, reg_rd, US_DIV32,
                        wr32_tout[31:AGE_W], wr32_baud[31:BAUD_W], wr32_sync[31:TIME_W],
                        wr32_ath[31:TW], wr32_tth[31:TW], ach_p[4], tch_p[4]};

    reg [31:0] rd;
    integer    j;

    always @* begin
        rd = 32'd0;
        if (s_ctrl) rd = rd | d_ctrl;
        if (s_stat) rd = rd | d_stat;
        if (s_frm)  rd = rd | d_frm;
        if (s_errc) rd = rd | d_errc;
        if (s_age)  rd = rd | d_age;
        if (s_tout) rd = rd | d_tout;
        if (s_baud) rd = rd | d_baud;
        if (s_sync) rd = rd | d_sync;
        if (s_swc)  rd = rd | d_swc;
        if (s_ath)  rd = rd | d_ath;
        if (s_tth)  rd = rd | d_tth;
        if (s_cap)  rd = rd | d_cap;
        if (s_cap2) rd = rd | d_cap2;
        if (s_ver)  rd = rd | d_ver;
        if (s_id)   rd = rd | d_id;
        if (s_cap3) rd = rd | d_cap3;
        for (j = 0; j < NCH; j = j + 1)
            if (s_ch[j] & seen_q) rd = rd | {{(32-CH_W){1'b0}}, rc_data_o[j*CH_W +: CH_W]};
    end

    wire hit_rw = s_ctrl | s_stat | s_tout | s_baud | s_sync | s_swc | s_ath | s_tth;
    wire hit_ro = s_frm | s_errc | s_age | s_cap | s_cap2 | s_ver | s_id | s_cap3 | (|s_ch);

    always @* begin
        reg_rdata = rd;
        reg_err   = ~(hit_rw | hit_ro) | (reg_pwrite & hit_ro);
    end

endmodule
