//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_apb_failsafe.v
//  Module      : nexa_apb_failsafe
//  Description : Failsafe / watchdog / arm controller (APB slot 19, base
//                0x4001_3000). Hardware-autonomous: motor_en_o and the failsafe
//                action are produced by flops, they do NOT need the CPU.
//                Technology-neutral IEEE 1364-2001 Verilog, fully parameterised,
//                no vendor primitives, no latches, no gated clocks, registered
//                outputs for clean hierarchical STA / ASIC physical design.
//  Clock/Reset : clk / rst_n (async assert, active-low, sync release outside)
//                por_n = power-on reset, used ONLY by the reset-cause register
//                so that it survives a watchdog reset. Single-reset systems tie
//                por_n = rst_n (the cause register then reads POR after reset).
//  Version     : 1.2  (area-optimised: down counters, reset-less datapath flops,
//                      optional features, optional shared tick, optional light APB)
//
//  Area / layout levers (all parameters, all removed at elaboration):
//    TICK_EXT = 1   use tick_i (e.g. nexa_apb_timer tc_o[0] in periodic mode)
//                   instead of the internal divider: removes 2*TICK_W+1 flops
//    HAS_WIN  = 0   removes the WDT window register and comparator
//    HAS_AUTODIS=0  removes the auto-disarm register and counter
//    HB_SHARED = 1  one timeout register for all heartbeat sources (HB_TMO[i] alias
//                   the same register): removes (NUM_HB-1)*HB_W flops
//    HAS_DIAG  = 0  no IRQ and no sticky diagnostics (IRQ_EN, IRQ_STAT, ARM_FAIL and
//                   WDT_STAT.BAD_KICK read 0, writes ignored, irq_o = 0): ~20 flops
//    FIXED_LATCH=1  every source is always latched (SRC_LATCH reads all ones, writes
//                   ignored): removes NUM_SRC flops
//    HAS_T2    = 0  no WDT_T2 register, stage 2 lasts as long as stage 1 (T1): CNT_W flops
//    TICK_FIXED= 1  internal divider is the constant TICK_DIV_RST, no TICK_DIV register
//                   (TICK_DIV reads 0): TICK_W flops
//    APB_LIGHT = 1  combinational PRDATA/PSLVERR, no nexa_apb_regif: removes 33 flops
//                   (PRDATA path then runs paddr -> read mux -> prdata inside the
//                   APB access phase; use when the SoC bus has timing margin)
//    HB_W / CNT_W / DEB_W / TICK_W   counter widths (heartbeat / watchdog+
//                   auto-disarm / debounce / internal divider)
//    NUM_HB / NUM_FLT / NUM_PREARM   number of inputs
//  All counters are down counters (decrement + zero detect): there is no
//  magnitude comparator except the optional window one.
//
//  Sources (NUM_SRC = NUM_HB + NUM_FLT + 1, max 31):
//     [NUM_HB-1:0]                 heartbeat timeouts (RC, MAVLink, GPS ...)
//     [NUM_HB+NUM_FLT-1:NUM_HB]    debounced fault inputs (battery, IMU ...)
//     [NUM_SRC-1]                  watchdog (stage 1 or later)
//  Each source has: enable (SRC_EN), latch (SRC_LATCH), action (SRC_ACT, 2 bit):
//     0 NONE (log only)  1 HOLD (hover)  2 LAND (controlled descent)  3 KILL
//  The highest active action wins -> fs_action_o. KILL also drops motor_en_o.
//  WDT stage 2 (no kick for T1+T2) forces KILL when WDT_EXP_KILL = 1.
//
//  Register map (byte offsets, 32-bit, word aligned):
//   0x000 CTRL       RW   [0] MON_EN  [1] RC_ARM_EN  [2] THR_REQ  [3] KILL_DISARM
//   0x004 TICK_DIV   RW   [TICK_W-1:0]  tick = (TICK_DIV+1) clks (RAZ/WI if TICK_EXT)
//   0x008 STATUS     RO   [1:0] ARM_STATE [2] ARMED [3] MOTOR_EN [5:4] FS_ACTION
//                         [6] FS_ACTIVE [8:7] WDT_STAGE
//   0x00C ARM_CMD    WO   key [31:16]=0xA5A5, [3:0]: 0 DISARM 1 ARM 2 KILL 3 CLEAR
//   0x010 ARM_FAIL   R/W1C [0] PREARM [1] FS_ACTIVE [2] THR_NOT_LOW [3] LOCKOUT
//                         [4] BAD_KEY
//   0x014 PRE_MASK   RW   [NUM_PREARM-1:0] 1 = this pre-arm input is required
//   0x018 PRE_STAT   RO   [NUM_PREARM-1:0] live pre-arm inputs
//   0x01C AUTO_DIS   RW   [CNT_W-1:0] ticks of low throttle -> disarm (0 = off)
//                         (RAZ/WI if HAS_AUTODIS = 0)
//   0x020 SRC_EN     RW   [NUM_SRC-1:0]
//   0x024 SRC_LATCH  RW   [NUM_SRC-1:0] 1 = trigger stays until cleared
//   0x028 SRC_LIVE   RO   [NUM_SRC-1:0] raw live triggers
//   0x02C SRC_STAT   R/W1C [NUM_SRC-1:0] latched triggers
//   0x030 SRC_ACT0   RW   sources 0..15,  2 bits each
//   0x034 SRC_ACT1   RW   sources 16..30, 2 bits each
//   0x038 FLT_DEB    RW   [DEB_W-1:0] debounce ticks for all fault inputs
//   0x03C IRQ_EN     RW   [5:0]
//   0x040 IRQ_STAT   R/W1C [0] WDT_PRE [1] WDT_EXP [2] WDT_EARLY [3] FS_TRIG
//                         [4] ARM_CHG [5] ARM_REJ
//   0x080 WDT_CTRL   RW   [0] EN [1] RST_EN [2] WIN_EN [3] HWKICK_EN [4] HALT_EN
//                         [5] LOCK (write 1 = set, clears only by rst_n)
//   0x084 WDT_T1     RW   [CNT_W-1:0] ticks, stage 0 -> 1
//   0x088 WDT_T2     RW   [CNT_W-1:0] ticks, stage 1 -> 2 (RAZ/WI if HAS_T2 = 0: stage 2 = T1)
//   0x08C WDT_WIN    RW   [CNT_W-1:0] kick accepted while REMAINING <= WIN
//                         (RAZ/WI if HAS_WIN = 0)
//   0x090 WDT_KICK   WO   write 0x5AFE_C0DE (full word) = kick
//   0x094 WDT_CNT    RO   [CNT_W-1:0] remaining ticks of the current stage
//   0x098 WDT_STAT   RO/W1C [1:0] STAGE, [8] BAD_KICK (W1C)
//   0x09C RST_CAUSE  R/W1C [0] POR  [1] WDT   (por_n domain)
//   0x100 + 4*i HB_TMO[i]  RW  [HB_W-1:0] heartbeat timeout of source i
//   0xF00 CAP        RO   [7:0] NUM_HB [15:8] NUM_FLT [31:16] 0x4653 ("FS")
//   0xF04 CAP2       RO   [7:0] CNT_W [15:8] DEB_W [23:16] NUM_PREARM [31:24] TICK_W
//   0xF08 VERSION    RO   0x0001_0300
//   0xF0C CAP3       RO   [7:0] HB_W [8] HAS_WIN [9] HAS_AUTODIS [10] TICK_EXT [11] APB_LIGHT
//                         [12] HB_SHARED [13] HAS_DIAG [14] FIXED_LATCH [15] HAS_T2
//                         [16] TICK_FIXED
//
//  Notes       : - Byte strobes honoured on RW registers.
//                - PSLVERR: write to RO, access to unmapped / unaligned address,
//                  write to a locked WDT register. PSLVERR depends on address,
//                  direction and lock state only (regif rule), so a wrong key is
//                  NOT a bus error: it sets ARM_FAIL.BAD_KEY / WDT_STAT.BAD_KICK.
//                - Registers of removed features are RAZ/WI (no error) so the
//                  same firmware runs on every configuration (read CAP3).
//                - Timeouts are loaded into the down counters at kick / alive /
//                  enable; a new value applies at the next load.
//                - Inputs alive_i must be synchronous pulses. All other inputs
//                  can be asynchronous when IN_SYNC >= 2 (nexa_cdc_sync).
//                - wdt_rst_req_o goes to the SoC reset controller, which must
//                  synchronise and stretch it. Do not wire it straight into
//                  rst_n of this block.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_apb_failsafe #(
    parameter NUM_HB       = 3,           // heartbeat sources, 1..16
    parameter NUM_FLT      = 4,           // fault inputs, 1..14 (NUM_HB+NUM_FLT <= 30)
    parameter NUM_PREARM   = 4,           // pre-arm inputs, 1..31
    parameter CNT_W        = 16,          // watchdog / auto-disarm counters, 4..31
    parameter HB_W         = 12,          // heartbeat counters, 4..31
    parameter DEB_W        = 5,           // debounce counters, 2..31
    parameter TICK_W       = 17,          // internal tick divider, 8..31
    parameter TICK_EXT     = 0,           // 1 = use tick_i, no internal divider
    parameter HAS_WIN      = 1,           // 0 = no watchdog window
    parameter HAS_AUTODIS  = 1,           // 0 = no auto-disarm
    parameter APB_LIGHT    = 0,           // 1 = combinational APB read, no regif flops
    parameter HB_SHARED    = 0,           // 1 = one timeout register for all heartbeats
    parameter HAS_DIAG     = 1,           // 0 = no IRQ, no sticky diagnostic flags
    parameter FIXED_LATCH  = 0,           // 1 = all sources always latched, no SRC_LATCH
    parameter HAS_T2       = 1,           // 0 = stage-2 timeout = T1, no WDT_T2 register
    parameter TICK_FIXED   = 0,           // 1 = constant divider, no TICK_DIV register
    parameter IN_SYNC      = 0,           // 0 = inputs already synchronous, or >= 2
    parameter RST_HOLD     = 16,          // clks wdt_rst_req_o stays high, 1..65535
    parameter WDT_EXP_KILL = 1,           // 1 = WDT stage 2 forces KILL
    // reset values: lets an ASIC integrator burn in a safe default so the
    // failsafe works before any firmware has run
    parameter TICK_DIV_RST = 99999,       // 1 ms @ 100 MHz (needs TICK_W >= 17)
    parameter MON_EN_RST   = 0,
    parameter WDT_EN_RST   = 0,
    parameter WDT_T1_RST   = 1000,
    parameter WDT_T2_RST   = 1000,
    parameter HB_TMO_RST   = 500,
    parameter [31:0] SRC_EN_RST  = 32'd0,
    parameter [63:0] ACT_RST_VAL = 64'd0
) (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 por_n,

    // APB slave
    input  wire                 psel,
    input  wire                 penable,
    input  wire                 pwrite,
    input  wire [11:0]          paddr,
    input  wire [31:0]          pwdata,
    input  wire [3:0]           pstrb,
    output wire [31:0]          prdata,
    output wire                 pready,
    output wire                 pslverr,

    // time base
    input  wire                 tick_i,       // used when TICK_EXT = 1 (sync pulse)
    output wire                 tick_o,       // tick in use (share it with other IPs)

    // monitored inputs
    input  wire [NUM_HB-1:0]    alive_i,      // sync pulse per heartbeat source
    input  wire [NUM_FLT-1:0]   flt_i,        // fault levels (active high)
    input  wire [NUM_PREARM-1:0] prearm_i,    // pre-arm checks (1 = OK)
    input  wire                 rc_arm_i,     // RC arm switch level
    input  wire                 thr_low_i,    // throttle at minimum / landed
    input  wire                 wdt_halt_i,   // debug halt (freezes WDT)
    input  wire                 wdt_kick_i,   // hardware kick (rising edge)

    // outputs (all registered)
    output wire                 armed_o,
    output wire                 motor_en_o,   // -> Mixer / PWM enable
    output wire [1:0]           arm_state_o,
    output wire [1:0]           fs_action_o,  // 0 none 1 hold 2 land 3 kill
    output wire                 fs_active_o,
    output wire                 fs_kill_o,
    output wire                 wdt_rst_req_o,
    output wire                 irq_o
);

    localparam NUM_SRC = NUM_HB + NUM_FLT + 1;
    localparam W_LVL   = NUM_FLT + NUM_PREARM + 4;

    // constant function: ceil(log2(v)), v >= 1
    function integer clog2;
        input integer v;
        integer i;
        begin
            clog2 = 0;
            for (i = 1; i < v; i = i * 2) clog2 = clog2 + 1;
        end
    endfunction

    localparam HOLD_W = (RST_HOLD > 1) ? clog2(RST_HOLD) : 1;

`ifndef SYNTHESIS
    initial begin
        if (NUM_HB < 1 || NUM_HB > 16)           $display("nexa_apb_failsafe: NUM_HB must be 1..16");
        if (NUM_FLT < 1 || NUM_HB + NUM_FLT > 30) $display("nexa_apb_failsafe: NUM_FLT must be >=1 and NUM_HB+NUM_FLT <= 30");
        if (NUM_PREARM < 1 || NUM_PREARM > 31)   $display("nexa_apb_failsafe: NUM_PREARM must be 1..31");
        if (CNT_W < 4 || CNT_W > 31)             $display("nexa_apb_failsafe: CNT_W must be 4..31");
        if (HB_W < 4 || HB_W > 31)               $display("nexa_apb_failsafe: HB_W must be 4..31");
        if (DEB_W < 2 || DEB_W > 31)             $display("nexa_apb_failsafe: DEB_W must be 2..31");
        if (TICK_W < 8 || TICK_W > 31)           $display("nexa_apb_failsafe: TICK_W must be 8..31");
        if (IN_SYNC != 0 && IN_SYNC < 2)         $display("nexa_apb_failsafe: IN_SYNC must be 0 or >= 2");
        if (RST_HOLD < 1 || RST_HOLD > 65535)    $display("nexa_apb_failsafe: RST_HOLD must be 1..65535");
        if (TICK_EXT == 0 && TICK_DIV_RST >= (1 << TICK_W))
                                                 $display("nexa_apb_failsafe: TICK_DIV_RST does not fit TICK_W");
    end
`endif

    //--------------------------------------------------------------------------
    // APB front-end (zero wait-state, registered PRDATA/PSLVERR)
    //--------------------------------------------------------------------------
    wire        reg_wr, reg_rd, reg_pwrite;
    wire [11:0] reg_addr;
    wire [31:0] reg_wdata;
    wire [3:0]  reg_wstrb;
    reg  [31:0] reg_rdata;
    reg         reg_err;

    generate
        if (APB_LIGHT != 0) begin : g_apb_light
            // zero wait state, combinational read data: PREADY = 1, PRDATA valid in
            // the access phase, PSLVERR only while PSEL & PENABLE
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

    wire [31:0] strb_mask = {{8{reg_wstrb[3]}}, {8{reg_wstrb[2]}},
                             {8{reg_wstrb[1]}}, {8{reg_wstrb[0]}}};
    wire [31:0] wd_m      = reg_wdata & strb_mask;

    function [31:0] byte_merge;
        input [31:0] old_val;
        input [31:0] new_masked;
        input [31:0] mask;
        begin
            byte_merge = (old_val & ~mask) | new_masked;
        end
    endfunction

    //--------------------------------------------------------------------------
    // Address decode
    //--------------------------------------------------------------------------
    localparam [9:0] W_CTRL    = 10'h000,   // 0x000
                     W_TICKDIV = 10'h001,   // 0x004
                     W_STATUS  = 10'h002,   // 0x008
                     W_ARMCMD  = 10'h003,   // 0x00C
                     W_ARMFAIL = 10'h004,   // 0x010
                     W_PREMASK = 10'h005,   // 0x014
                     W_PRESTAT = 10'h006,   // 0x018
                     W_AUTODIS = 10'h007,   // 0x01C
                     W_SRCEN   = 10'h008,   // 0x020
                     W_SRCLAT  = 10'h009,   // 0x024
                     W_SRCLIVE = 10'h00A,   // 0x028
                     W_SRCSTAT = 10'h00B,   // 0x02C
                     W_ACT0    = 10'h00C,   // 0x030
                     W_ACT1    = 10'h00D,   // 0x034
                     W_FLTDEB  = 10'h00E,   // 0x038
                     W_IRQEN   = 10'h00F,   // 0x03C
                     W_IRQSTAT = 10'h010,   // 0x040
                     W_WDTCTRL = 10'h020,   // 0x080
                     W_WDTT1   = 10'h021,   // 0x084
                     W_WDTT2   = 10'h022,   // 0x088
                     W_WDTWIN  = 10'h023,   // 0x08C
                     W_WDTKICK = 10'h024,   // 0x090
                     W_WDTCNT  = 10'h025,   // 0x094
                     W_WDTSTAT = 10'h026,   // 0x098
                     W_CAUSE   = 10'h027,   // 0x09C
                     W_CAP     = 10'h3C0,   // 0xF00
                     W_CAP2    = 10'h3C1,   // 0xF04
                     W_VER     = 10'h3C2,   // 0xF08
                     W_CAP3    = 10'h3C3;   // 0xF0C

    wire        aligned  = (reg_addr[1:0] == 2'b00);
    wire [9:0]  widx     = reg_addr[11:2];
    wire        hb_range = aligned && (widx[9:4] == 6'h04);       // 0x100..0x13C
    wire [3:0]  hb_idx   = widx[3:0];
    localparam [4:0] NUM_HB_5 = NUM_HB;
    wire        hb_valid = hb_range && ({1'b0, hb_idx} < NUM_HB_5);

    wire wr_ok       = reg_wr & aligned;
    wire wr_ctrl     = wr_ok & (widx == W_CTRL);
    wire wr_tickdiv  = wr_ok & (widx == W_TICKDIV);
    wire wr_armcmd   = wr_ok & (widx == W_ARMCMD);
    wire wr_armfail  = wr_ok & (widx == W_ARMFAIL);
    wire wr_premask  = wr_ok & (widx == W_PREMASK);
    wire wr_autodis  = wr_ok & (widx == W_AUTODIS);
    wire wr_srcen    = wr_ok & (widx == W_SRCEN);
    wire wr_srclat   = wr_ok & (widx == W_SRCLAT);
    wire wr_srcstat  = wr_ok & (widx == W_SRCSTAT);
    wire wr_act0     = wr_ok & (widx == W_ACT0);
    wire wr_act1     = wr_ok & (widx == W_ACT1);
    wire wr_fltdeb   = wr_ok & (widx == W_FLTDEB);
    wire wr_irqen    = wr_ok & (widx == W_IRQEN);
    wire wr_irqstat  = wr_ok & (widx == W_IRQSTAT);
    wire wr_wdtctrl  = wr_ok & (widx == W_WDTCTRL);
    wire wr_wdtt1    = wr_ok & (widx == W_WDTT1);
    wire wr_wdtt2    = wr_ok & (widx == W_WDTT2);
    wire wr_wdtwin   = wr_ok & (widx == W_WDTWIN);
    wire wr_wdtkick  = wr_ok & (widx == W_WDTKICK);
    wire wr_wdtstat  = wr_ok & (widx == W_WDTSTAT);
    wire wr_cause    = wr_ok & (widx == W_CAUSE);

    //--------------------------------------------------------------------------
    // Input synchronisers (optional, one instance for all level inputs)
    //--------------------------------------------------------------------------
    wire [W_LVL-1:0] lvl_raw = {wdt_kick_i, wdt_halt_i, thr_low_i, rc_arm_i, prearm_i, flt_i};
    wire [W_LVL-1:0] lvl_s;

    generate
        if (IN_SYNC >= 2) begin : g_sync
            nexa_cdc_sync #(.WIDTH(W_LVL), .STAGES(IN_SYNC)) u_sync (
                .clk(clk), .rst_n(rst_n), .d_i(lvl_raw), .q_o(lvl_s)
            );
        end else begin : g_nosync
            assign lvl_s = lvl_raw;
        end
    endgenerate

    wire [NUM_FLT-1:0]    flt_s     = lvl_s[NUM_FLT-1:0];
    wire [NUM_PREARM-1:0] prearm_s  = lvl_s[NUM_FLT +: NUM_PREARM];
    wire                  rc_arm_s  = lvl_s[NUM_FLT + NUM_PREARM];
    wire                  thr_low_s = lvl_s[NUM_FLT + NUM_PREARM + 1];
    wire                  halt_s    = lvl_s[NUM_FLT + NUM_PREARM + 2];
    wire                  kick_s    = lvl_s[NUM_FLT + NUM_PREARM + 3];

    //--------------------------------------------------------------------------
    // Constants
    //--------------------------------------------------------------------------
    localparam [TICK_W-1:0] TICKDIV_RV = TICK_DIV_RST;
    localparam [CNT_W-1:0]  T1_RV      = WDT_T1_RST;
    localparam [CNT_W-1:0]  T2_RV      = WDT_T2_RST;
    localparam [HB_W-1:0]   HBT_RV     = HB_TMO_RST;
    localparam [31:0]       SRCEN_RV   = SRC_EN_RST;
    localparam [63:0]       ACT_RV     = ACT_RST_VAL;
    localparam [HOLD_W-1:0] HOLD_M1    = RST_HOLD - 1;
    localparam [31:0]       WDT_KEY    = 32'h5AFE_C0DE;
    localparam [15:0]       ARM_KEY    = 16'hA5A5;

    //--------------------------------------------------------------------------
    // Registers (always present)
    //--------------------------------------------------------------------------
    reg [3:0]             ctrl_q;        // {KILL_DISARM, THR_REQ, RC_ARM_EN, MON_EN}
    reg [NUM_PREARM-1:0]  premask_q;
    reg [NUM_SRC-1:0]     srcen_q, srcstat_q;
    reg [DEB_W-1:0]       fltdeb_q;
    reg [4:0]             wdt_ctrl_q;    // {HALT_EN, HWKICK_EN, WIN_EN, RST_EN, EN}
    reg                   lock_q;
    reg [CNT_W-1:0]       wdt_t1_q;
    wire [NUM_HB*HB_W-1:0] hb_tmo_w;       // heartbeat timeouts (separate or shared)
    reg [NUM_SRC*2-1:0]   act_q;

    // Registers of optional features: real flops only when the feature exists
    wire [NUM_SRC-1:0] srclat_w;           // SRC_LATCH value (register or constant)
    wire [CNT_W-1:0]   wdt_t2_w;           // WDT_T2 value (register or T1)
    wire [TICK_W-1:0]  tickdiv_w;
    wire [CNT_W-1:0]   win_w, autodis_w;

    wire [NUM_SRC-1:0]  srclive_w;
    wire [CNT_W-1:0]    wdt_cnt_w;
    wire [1:0]          wdt_stage_w;
    wire                tick_w;

    // 32-bit zero-extended views (no zero-width replication needed)
    wire [31:0] tickdiv_ext, premask_ext, prestat_ext, autodis_ext, srcen_ext,
                srclat_ext, srclive_ext, srcstat_ext, fltdeb_ext,
                wt1_ext, wt2_ext, wwin_ext, wcnt_ext;
    wire [63:0] act_ext;

    assign tickdiv_ext[TICK_W-1:0]   = tickdiv_w;
    assign tickdiv_ext[31:TICK_W]    = {(32-TICK_W){1'b0}};
    assign premask_ext[NUM_PREARM-1:0] = premask_q;
    assign premask_ext[31:NUM_PREARM]  = {(32-NUM_PREARM){1'b0}};
    assign prestat_ext[NUM_PREARM-1:0] = prearm_s;
    assign prestat_ext[31:NUM_PREARM]  = {(32-NUM_PREARM){1'b0}};
    assign autodis_ext[CNT_W-1:0]    = autodis_w;
    assign autodis_ext[31:CNT_W]     = {(32-CNT_W){1'b0}};
    assign srcen_ext[NUM_SRC-1:0]    = srcen_q;
    assign srcen_ext[31:NUM_SRC]     = {(32-NUM_SRC){1'b0}};
    assign srclat_ext[NUM_SRC-1:0]   = srclat_w;
    assign srclat_ext[31:NUM_SRC]    = {(32-NUM_SRC){1'b0}};
    assign srclive_ext[NUM_SRC-1:0]  = srclive_w;
    assign srclive_ext[31:NUM_SRC]   = {(32-NUM_SRC){1'b0}};
    assign srcstat_ext[NUM_SRC-1:0]  = srcstat_q;
    assign srcstat_ext[31:NUM_SRC]   = {(32-NUM_SRC){1'b0}};
    assign fltdeb_ext[DEB_W-1:0]     = fltdeb_q;
    assign fltdeb_ext[31:DEB_W]      = {(32-DEB_W){1'b0}};
    assign wt1_ext[CNT_W-1:0]        = wdt_t1_q;
    assign wt1_ext[31:CNT_W]         = {(32-CNT_W){1'b0}};
    assign wt2_ext[CNT_W-1:0]        = wdt_t2_w;
    assign wt2_ext[31:CNT_W]         = {(32-CNT_W){1'b0}};
    assign wwin_ext[CNT_W-1:0]       = win_w;
    assign wwin_ext[31:CNT_W]        = {(32-CNT_W){1'b0}};
    assign wcnt_ext[CNT_W-1:0]       = wdt_cnt_w;
    assign wcnt_ext[31:CNT_W]        = {(32-CNT_W){1'b0}};
    assign act_ext[NUM_SRC*2-1:0]    = act_q;
    assign act_ext[63:NUM_SRC*2]     = {(64-NUM_SRC*2){1'b0}};

    wire [31:0] ctrl_n    = byte_merge({28'd0, ctrl_q},   wd_m, strb_mask);
    wire [31:0] tickdiv_n = byte_merge(tickdiv_ext,       wd_m, strb_mask);
    wire [31:0] premask_n = byte_merge(premask_ext,       wd_m, strb_mask);
    wire [31:0] autodis_n = byte_merge(autodis_ext,       wd_m, strb_mask);
    wire [31:0] srcen_n   = byte_merge(srcen_ext,         wd_m, strb_mask);
    wire [31:0] srclat_n  = byte_merge(srclat_ext,        wd_m, strb_mask);
    wire [31:0] fltdeb_n  = byte_merge(fltdeb_ext,        wd_m, strb_mask);
    wire [31:0] wctrl_n   = byte_merge({26'd0, lock_q, wdt_ctrl_q}, wd_m, strb_mask);
    wire [31:0] wt1_n     = byte_merge(wt1_ext,           wd_m, strb_mask);
    wire [31:0] wt2_n     = byte_merge(wt2_ext,           wd_m, strb_mask);
    wire [31:0] wwin_n    = byte_merge(wwin_ext,          wd_m, strb_mask);

    //--------------------------------------------------------------------------
    // Time base: internal down-counter divider, or external tick (TICK_EXT = 1)
    //--------------------------------------------------------------------------
    generate
        if (TICK_EXT != 0) begin : g_tick_x
            assign tick_w    = tick_i;
            assign tickdiv_w = {TICK_W{1'b0}};
        end else begin : g_tick_i
            wire [TICK_W-1:0] div_v;      // reload value (register or constant)
            reg  [TICK_W-1:0] cnt_q;      // down counter
            reg               tick_q;

            if (TICK_FIXED != 0) begin : g_fixed
                assign div_v     = TICKDIV_RV;
                assign tickdiv_w = {TICK_W{1'b0}};
            end else begin : g_prog
                reg [TICK_W-1:0] div_q;
                always @(posedge clk or negedge rst_n) begin
                    if (!rst_n)          div_q <= TICKDIV_RV;
                    else if (wr_tickdiv) div_q <= tickdiv_n[TICK_W-1:0];
                end
                assign div_v     = div_q;
                assign tickdiv_w = div_q;
            end

            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    cnt_q  <= {TICK_W{1'b0}};
                    tick_q <= 1'b0;
                end else if (~(|cnt_q)) begin
                    cnt_q  <= div_v;
                    tick_q <= 1'b1;
                end else begin
                    cnt_q  <= cnt_q - {{(TICK_W-1){1'b0}}, 1'b1};
                    tick_q <= 1'b0;
                end
            end

            assign tick_w = tick_q;
        end
    endgenerate

    assign tick_o = tick_w;

    //--------------------------------------------------------------------------
    // Optional registers: watchdog window, auto-disarm limit
    //--------------------------------------------------------------------------
    generate
        if (HAS_WIN != 0) begin : g_win
            reg [CNT_W-1:0] win_q;
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n)                          win_q <= {CNT_W{1'b0}};
                else if (wr_wdtwin && !lock_q)       win_q <= wwin_n[CNT_W-1:0];
            end
            assign win_w = win_q;
        end else begin : g_nowin
            assign win_w = {CNT_W{1'b0}};
        end

        if (HAS_AUTODIS != 0) begin : g_ad
            reg [CNT_W-1:0] ad_q;
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n)          ad_q <= {CNT_W{1'b0}};
                else if (wr_autodis) ad_q <= autodis_n[CNT_W-1:0];
            end
            assign autodis_w = ad_q;
        end else begin : g_noad
            assign autodis_w = {CNT_W{1'b0}};
        end

        if (FIXED_LATCH != 0) begin : g_latch_fixed
            assign srclat_w = {NUM_SRC{1'b1}};
        end else begin : g_latch_prog
            reg [NUM_SRC-1:0] lat_q;
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n)         lat_q <= {NUM_SRC{1'b1}};
                else if (wr_srclat) lat_q <= srclat_n[NUM_SRC-1:0];
            end
            assign srclat_w = lat_q;
        end

        if (HAS_T2 != 0) begin : g_t2
            reg [CNT_W-1:0] t2_q;
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n)                        t2_q <= T2_RV;
                else if (wr_wdtt2 && !lock_q)      t2_q <= wt2_n[CNT_W-1:0];
            end
            assign wdt_t2_w = t2_q;
        end else begin : g_not2
            assign wdt_t2_w = wdt_t1_q;           // stage 2 as long as stage 1
        end
    endgenerate

    //--------------------------------------------------------------------------
    // Registered command / key pulses
    //--------------------------------------------------------------------------
    wire arm_key_ok = (reg_wstrb == 4'hF) && (reg_wdata[31:16] == ARM_KEY) &&
                      (reg_wdata[15:4] == 12'd0);
    wire wdt_key_ok = (reg_wstrb == 4'hF) && (reg_wdata == WDT_KEY);

    reg cmd_arm_q, cmd_disarm_q, cmd_kill_q, cmd_clear_q;
    reg kick_sw_q, kick_prev_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cmd_arm_q    <= 1'b0;
            cmd_disarm_q <= 1'b0;
            cmd_kill_q   <= 1'b0;
            cmd_clear_q  <= 1'b0;
            kick_sw_q    <= 1'b0;
            kick_prev_q  <= 1'b0;
        end else begin
            cmd_arm_q    <= wr_armcmd & arm_key_ok & (reg_wdata[3:0] == 4'd1);
            cmd_disarm_q <= wr_armcmd & arm_key_ok & (reg_wdata[3:0] == 4'd0);
            cmd_kill_q   <= wr_armcmd & arm_key_ok & (reg_wdata[3:0] == 4'd2);
            cmd_clear_q  <= wr_armcmd & arm_key_ok & (reg_wdata[3:0] == 4'd3);
            kick_sw_q    <= wr_wdtkick & wdt_key_ok;
            kick_prev_q  <= kick_s;
        end
    end

    wire kick_hw_rise = kick_s & ~kick_prev_q;
    wire kick_w       = kick_sw_q | (wdt_ctrl_q[3] & kick_hw_rise);

    //--------------------------------------------------------------------------
    // Watchdog
    //--------------------------------------------------------------------------
    wire wdt_pre_w, wdt_exp_w, wdt_early_w;

    nexa_failsafe_wdt #(.CNT_W(CNT_W), .WINDOWED(HAS_WIN)) u_wdt (
        .clk(clk), .rst_n(rst_n),
        .tick_i(tick_w),
        .en_i(wdt_ctrl_q[0]),
        .halt_i(wdt_ctrl_q[4] & halt_s),
        .win_en_i(wdt_ctrl_q[2]),
        .kick_i(kick_w),
        .t1_i(wdt_t1_q), .t2_i(wdt_t2_w), .win_i(win_w),
        .cnt_o(wdt_cnt_w), .stage_o(wdt_stage_w),
        .pre_o(wdt_pre_w), .exp_o(wdt_exp_w), .early_o(wdt_early_w)
    );

    // reset request: registered, stretched RST_HOLD clks
    wire wdt_rst_event = wdt_exp_w & wdt_ctrl_q[1];

    reg                rst_req_q;
    reg [HOLD_W-1:0]   hold_q;               // no reset: loaded together with rst_req_q

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)                          rst_req_q <= 1'b0;
        else if (wdt_rst_event)              rst_req_q <= 1'b1;
        else if (rst_req_q && ~(|hold_q))    rst_req_q <= 1'b0;
    end

    always @(posedge clk) begin
        if (wdt_rst_event)                   hold_q <= HOLD_M1;
        else if (rst_req_q && (|hold_q))     hold_q <= hold_q - {{(HOLD_W-1){1'b0}}, 1'b1};
    end

    assign wdt_rst_req_o = rst_req_q;

    // reset cause: por_n domain, survives a watchdog reset
    reg  [1:0] cause_q;
    wire [1:0] cause_clr = {2{wr_cause}} & wd_m[1:0];

    always @(posedge clk or negedge por_n) begin
        if (!por_n) cause_q <= 2'b01;
        else        cause_q <= (cause_q & ~cause_clr) | {wdt_rst_event, 1'b0};
    end

    //--------------------------------------------------------------------------
    // Trigger monitors
    //--------------------------------------------------------------------------
    wire [NUM_HB+NUM_FLT-1:0] mon_trig;

    nexa_failsafe_mon #(.NUM_HB(NUM_HB), .NUM_FLT(NUM_FLT),
                        .HB_W(HB_W), .DEB_W(DEB_W)) u_mon (
        .clk(clk), .rst_n(rst_n),
        .tick_i(tick_w), .en_i(ctrl_q[0]),
        .alive_i(alive_i), .hb_tmo_i(hb_tmo_w),
        .flt_i(flt_s), .flt_deb_i(fltdeb_q),
        .trig_o(mon_trig)
    );

    assign srclive_w = {(wdt_stage_w != 2'd0), mon_trig};

    // WDT source is gated only by SRC_EN, the others also by MON_EN
    wire [NUM_SRC-1:0] gate_w   = {1'b1, {(NUM_HB+NUM_FLT){ctrl_q[0]}}};
    wire [NUM_SRC-1:0] trig_en  = srclive_w & srcen_q & gate_w;
    wire [NUM_SRC-1:0] act_src  = trig_en | (srclat_w & srcstat_q);

    wire [NUM_SRC-1:0] stat_clr = {NUM_SRC{cmd_clear_q}} |
                                  ({NUM_SRC{wr_srcstat}} & wd_m[NUM_SRC-1:0]);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) srcstat_q <= {NUM_SRC{1'b0}};
        else        srcstat_q <= (srcstat_q & ~stat_clr) | trig_en;   // HW set wins
    end

    //--------------------------------------------------------------------------
    // Per-source action registers and severity
    //--------------------------------------------------------------------------
    wire [NUM_SRC-1:0]   hold_v, land_v, kill_v;
    wire [NUM_SRC-1:0]   act_we;                 // per-source write enable
    wire [NUM_SRC*2-1:0] act_nv;                 // per-source new value
    reg  [31:0]          hb_rdata;
    integer              c, wi;

    // HB timeout selected by the address (shared by read mux and write merge)
    always @* begin
        hb_rdata = 32'd0;
        for (c = 0; c < NUM_HB; c = c + 1)
            if (hb_idx == c[3:0])
                hb_rdata = {{(32-HB_W){1'b0}}, hb_tmo_w[c*HB_W +: HB_W]};
    end

    wire [31:0] hb_n = byte_merge(hb_rdata, wd_m, strb_mask);

    genvar g;
    generate
        for (g = 0; g < NUM_SRC; g = g + 1) begin : g_src
            localparam integer GW = (g >= 16) ? (g - 16) : g;       // field in word
            localparam integer SB = GW / 4;                         // 4 fields / byte
            wire [1:0] a = act_q[g*2 +: 2];

            assign act_we[g]          = ((g >= 16) ? wr_act1 : wr_act0) & reg_wstrb[SB];
            assign act_nv[g*2 +: 2]   = reg_wdata[GW*2 +: 2];

            assign hold_v[g] = act_src[g] & (a == 2'd1);
            assign land_v[g] = act_src[g] & (a == 2'd2);
            assign kill_v[g] = act_src[g] & (a == 2'd3);
        end
    endgenerate

    // one always block per register: single driver, easy for lint and DFT
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            act_q <= ACT_RV[NUM_SRC*2-1:0];
        end else begin
            for (wi = 0; wi < NUM_SRC; wi = wi + 1)
                if (act_we[wi]) act_q[wi*2 +: 2] <= act_nv[wi*2 +: 2];
        end
    end

    // heartbeat timeouts: one register per source, or one shared register
    generate
        if (HB_SHARED != 0) begin : g_hb_shared
            reg [HB_W-1:0] one_q;
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n)                   one_q <= HBT_RV;
                else if (reg_wr && hb_valid)  one_q <= hb_n[HB_W-1:0];
            end
            assign hb_tmo_w = {NUM_HB{one_q}};
        end else begin : g_hb_sep
            reg [NUM_HB*HB_W-1:0] tmo_q;
            integer               hi;
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    tmo_q <= {NUM_HB{HBT_RV}};
                end else begin
                    for (hi = 0; hi < NUM_HB; hi = hi + 1)
                        if (reg_wr && hb_valid && (hb_idx == hi[3:0]))
                            tmo_q[hi*HB_W +: HB_W] <= hb_n[HB_W-1:0];
                end
            end
            assign hb_tmo_w = tmo_q;
        end
    endgenerate

    wire wdt_kill_w = (WDT_EXP_KILL != 0) & (wdt_stage_w == 2'd2);
    wire fs_kill_w  = (|kill_v) | wdt_kill_w;
    wire fs_land_w  = |land_v;
    wire fs_hold_w  = |hold_v;

    reg [1:0] fs_action_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) fs_action_q <= 2'd0;
        else        fs_action_q <= fs_kill_w ? 2'd3 : fs_land_w ? 2'd2 : fs_hold_w ? 2'd1 : 2'd0;
    end

    // active / kill are decoded from the 2-bit action flop (no extra flops)
    wire fs_active_d = |fs_action_q;
    wire fs_kill_d   = &fs_action_q;

    assign fs_action_o = fs_action_q;
    assign fs_active_o = fs_active_d;
    assign fs_kill_o   = fs_kill_d;

    //--------------------------------------------------------------------------
    // Arm / disarm
    //--------------------------------------------------------------------------
    wire [1:0] arm_state_w;
    wire       armed_w, motor_en_w, arm_chg_w;
    wire       rej_prearm_w, rej_fs_w, rej_thr_w, rej_lock_w;

    wire prearm_ok_w = &(prearm_s | ~premask_q);

    nexa_failsafe_arm #(.CNT_W(CNT_W), .HAS_AUTODIS(HAS_AUTODIS)) u_arm (
        .clk(clk), .rst_n(rst_n),
        .tick_i(tick_w),
        .cmd_arm_i(cmd_arm_q), .cmd_disarm_i(cmd_disarm_q),
        .cmd_kill_i(cmd_kill_q), .cmd_clear_i(cmd_clear_q),
        .rc_arm_en_i(ctrl_q[1]), .rc_arm_i(rc_arm_s),
        .prearm_ok_i(prearm_ok_w),
        .thr_req_i(ctrl_q[2]), .thr_low_i(thr_low_s),
        .fs_active_i(fs_active_d), .fs_kill_i(fs_kill_d),
        .kill_disarm_i(ctrl_q[3]),
        .auto_tmo_i(autodis_w),
        .state_o(arm_state_w), .armed_o(armed_w), .motor_en_o(motor_en_w),
        .chg_o(arm_chg_w),
        .rej_prearm_o(rej_prearm_w), .rej_fs_o(rej_fs_w),
        .rej_thr_o(rej_thr_w), .rej_lock_o(rej_lock_w)
    );

    assign armed_o     = armed_w;
    assign motor_en_o  = motor_en_w;
    assign arm_state_o = arm_state_w;

    //--------------------------------------------------------------------------
    // Interrupts and sticky diagnostics (HAS_DIAG)
    //--------------------------------------------------------------------------
    wire [5:0] irqen_w, irqstat_w;
    wire [4:0] armfail_w;
    wire       badkick_w, irq_w;

    generate
        if (HAS_DIAG != 0) begin : g_diag
            reg [5:0] irqen_q, irqstat_q;
            reg [4:0] armfail_q;
            reg       badkick_q, bad_key_q, act_prev_q, irq_q;

            wire [31:0] irqen_n = byte_merge({26'd0, irqen_q}, wd_m, strb_mask);

            wire [5:0] irq_ev = {(rej_prearm_w | rej_fs_w | rej_thr_w | rej_lock_w),
                                 arm_chg_w,
                                 (fs_active_d & ~act_prev_q),
                                 wdt_early_w, wdt_exp_w, wdt_pre_w};

            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    irqen_q    <= 6'd0;
                    irqstat_q  <= 6'd0;
                    armfail_q  <= 5'd0;
                    badkick_q  <= 1'b0;
                    bad_key_q  <= 1'b0;
                    act_prev_q <= 1'b0;
                    irq_q      <= 1'b0;
                end else begin
                    if (wr_irqen) irqen_q <= irqen_n[5:0];

                    // W1C flags: HW set wins over SW clear in the same cycle
                    irqstat_q <= (irqstat_q & ~({6{wr_irqstat}} & wd_m[5:0])) | irq_ev;
                    bad_key_q <= wr_armcmd & ~arm_key_ok;
                    armfail_q <= (armfail_q & ~({5{wr_armfail}} & wd_m[4:0])) |
                                 {bad_key_q, rej_lock_w, rej_thr_w, rej_fs_w, rej_prearm_w};
                    badkick_q <= (badkick_q & ~(wr_wdtstat & wd_m[8])) |
                                 (wr_wdtkick & ~wdt_key_ok);

                    act_prev_q <= fs_active_d;
                    irq_q      <= |(irqstat_q & irqen_q);
                end
            end

            assign irqen_w   = irqen_q;
            assign irqstat_w = irqstat_q;
            assign armfail_w = armfail_q;
            assign badkick_w = badkick_q;
            assign irq_w     = irq_q;
        end else begin : g_nodiag
            assign irqen_w   = 6'd0;
            assign irqstat_w = 6'd0;
            assign armfail_w = 5'd0;
            assign badkick_w = 1'b0;
            assign irq_w     = 1'b0;
        end
    endgenerate

    assign irq_o = irq_w;

    //--------------------------------------------------------------------------
    // Register write / sticky-flag logic
    //--------------------------------------------------------------------------
    wire wr_wdt_cfg_ok = ~lock_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ctrl_q        <= {1'b1, 1'b1, 1'b0, (MON_EN_RST != 0)};
            premask_q     <= {NUM_PREARM{1'b1}};
            srcen_q       <= SRCEN_RV[NUM_SRC-1:0];
            fltdeb_q      <= {DEB_W{1'b0}};
            wdt_ctrl_q    <= {2'b00, 1'b0, 1'b1, (WDT_EN_RST != 0)};
            lock_q        <= 1'b0;
            wdt_t1_q      <= T1_RV;
        end else begin
            if (wr_ctrl)    ctrl_q    <= ctrl_n[3:0];
            if (wr_premask) premask_q <= premask_n[NUM_PREARM-1:0];
            if (wr_srcen)   srcen_q   <= srcen_n[NUM_SRC-1:0];
            if (wr_fltdeb)  fltdeb_q  <= fltdeb_n[DEB_W-1:0];

            // watchdog configuration (frozen once LOCK is set)
            if (wr_wdtctrl && wr_wdt_cfg_ok) begin
                wdt_ctrl_q <= wctrl_n[4:0];
                lock_q     <= wctrl_n[5];
            end
            if (wr_wdtt1  && wr_wdt_cfg_ok) wdt_t1_q  <= wt1_n[CNT_W-1:0];
        end
    end

    //--------------------------------------------------------------------------
    // Read mux (combinational in reg_addr / reg_pwrite only, for u_regif)
    //--------------------------------------------------------------------------
    localparam [7:0]  N_HB8  = NUM_HB;
    localparam [7:0]  N_FLT8 = NUM_FLT;
    localparam [7:0]  N_PRE8 = NUM_PREARM;
    localparam [7:0]  CNT8   = CNT_W;
    localparam [7:0]  DEB8   = DEB_W;
    localparam [7:0]  TICK8  = TICK_W;
    localparam [7:0]  HBW8   = HB_W;
    localparam [0:0]  F_WIN  = (HAS_WIN != 0);
    localparam [0:0]  F_AD   = (HAS_AUTODIS != 0);
    localparam [0:0]  F_EXT  = (TICK_EXT != 0);
    localparam [0:0]  F_LT   = (APB_LIGHT != 0);
    localparam [0:0]  F_SH   = (HB_SHARED != 0);
    localparam [0:0]  F_DG   = (HAS_DIAG != 0);
    localparam [0:0]  F_FL   = (FIXED_LATCH != 0);
    localparam [0:0]  F_T2   = (HAS_T2 != 0);
    localparam [0:0]  F_TF   = (TICK_FIXED != 0);
    localparam [31:0] CAP_V  = {16'h4653, N_FLT8, N_HB8};
    localparam [31:0] CAP2_V = {TICK8, N_PRE8, DEB8, CNT8};
    localparam [31:0] CAP3_V = {15'd0, F_TF, F_T2, F_FL, F_DG, F_SH, F_LT, F_EXT, F_AD, F_WIN, HBW8};
    localparam [31:0] VER_V  = 32'h0001_0300;

    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;

        if (!aligned) begin
            reg_err = 1'b1;
        end else if (hb_range) begin
            if (hb_valid) reg_rdata = hb_rdata;
            else          reg_err   = 1'b1;
        end else begin
            case (widx)
                W_CTRL:    reg_rdata = {28'd0, ctrl_q};
                W_TICKDIV: reg_rdata = tickdiv_ext;
                W_STATUS: begin
                    reg_rdata = {23'd0, wdt_stage_w, fs_active_d, fs_action_q,
                                 motor_en_w, armed_w, arm_state_w};
                    reg_err   = reg_pwrite;
                end
                W_ARMCMD:  ;                                  // WO, reads 0
                W_ARMFAIL: reg_rdata = {27'd0, armfail_w};
                W_PREMASK: reg_rdata = premask_ext;
                W_PRESTAT: begin reg_rdata = prestat_ext; reg_err = reg_pwrite; end
                W_AUTODIS: reg_rdata = autodis_ext;
                W_SRCEN:   reg_rdata = srcen_ext;
                W_SRCLAT:  reg_rdata = srclat_ext;
                W_SRCLIVE: begin reg_rdata = srclive_ext; reg_err = reg_pwrite; end
                W_SRCSTAT: reg_rdata = srcstat_ext;
                W_ACT0:    reg_rdata = act_ext[31:0];
                W_ACT1:    reg_rdata = act_ext[63:32];
                W_FLTDEB:  reg_rdata = fltdeb_ext;
                W_IRQEN:   reg_rdata = {26'd0, irqen_w};
                W_IRQSTAT: reg_rdata = {26'd0, irqstat_w};
                W_WDTCTRL: begin
                    reg_rdata = {26'd0, lock_q, wdt_ctrl_q};
                    reg_err   = reg_pwrite & lock_q;
                end
                W_WDTT1:   begin reg_rdata = wt1_ext;  reg_err = reg_pwrite & lock_q; end
                W_WDTT2:   begin reg_rdata = wt2_ext & {32{F_T2}}; reg_err = reg_pwrite & lock_q & F_T2; end
                W_WDTWIN:  begin reg_rdata = wwin_ext; reg_err = reg_pwrite & lock_q & F_WIN; end
                W_WDTKICK: ;                                  // WO, reads 0
                W_WDTCNT:  begin reg_rdata = wcnt_ext; reg_err = reg_pwrite; end
                W_WDTSTAT: reg_rdata = {23'd0, badkick_w, 6'd0, wdt_stage_w};
                W_CAUSE:   reg_rdata = {30'd0, cause_q};
                W_CAP:     begin reg_rdata = CAP_V;  reg_err = reg_pwrite; end
                W_CAP2:    begin reg_rdata = CAP2_V; reg_err = reg_pwrite; end
                W_VER:     begin reg_rdata = VER_V;  reg_err = reg_pwrite; end
                W_CAP3:    begin reg_rdata = CAP3_V; reg_err = reg_pwrite; end
                default:   reg_err = 1'b1;
            endcase
        end
    end

endmodule
