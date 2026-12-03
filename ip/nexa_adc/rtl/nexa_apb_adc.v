//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_apb_adc.v
//  Module      : nexa_apb_adc
//  Description : APB ADC subsystem (APB slot NEXA_APB_ADC, 0x4001_6000).
//                Digital SAR controller + channel sequencer + result FIFO +
//                window watchdog + IRQ. The analog front end (S/H, CDAC,
//                comparator, input mux) is a macro connected through the
//                adc_* pins; see README for the contract.
//  Clock/Reset : clk / rst_n (async assert, active-low); one clock domain.
//  Version     : 1.4
//  Parameters  : NUM_CH    analog channels, 1..8
//                RES       bits, 8..16
//                FIFO_AW   result FIFO depth = 2^FIFO_AW
//                HAS_FIFO  0 = no FIFO at all (saves ~(RES+3)*2^FIFO_AW flops;
//                          FSTAT = 0, FIFO reads EMPTY, OVR never set)
//                CMP_SYNC  1 = 2-FF sync on comparator output (div >= 2)
//                NUM_TRIG  external trigger inputs, 1..8 (source select in TRIGCFG)
//                OVS_MAX   max log2 oversampling, 0 = no averaging hardware, <=7
//                HAS_TEST  1 = digital self-test (comparator loopback) present
//                RES_PIPE  1 = one extra register stage on the result path (cuts the
//                          done -> FIFO / DATAn / watchdog paths for high clock rates;
//                          costs RES+4 flops; ignored when OVS_MAX > 0, whose averaging
//                          stage is already pipelined)
//
//  Register map (offset from slot base)
//    0x000 CTRL    RW  [0] EN  [1] CONT  [2] EXT_TRIG_EN  [3] START (W, reads 0)
//                      [4] FIFO_EN
//    0x004 STATUS  W1C [0] EOS  [1] OVR  [2] WD_LO  [3] WD_HI  (sticky)
//                  RO  [8] BUSY [9] FIFO_EMPTY [10] READY
//    0x008 IRQ_EN  RW  [0] EOS [1] OVR [2] WD_LO [3] WD_HI [4] FIFO_NE
//    0x00C CLKCFG  RW  [7:0] DIV  [11:8] SMP  [23:16] STARTUP
//                      tick = clk/(DIV+1); sample = SMP+1 ticks;
//                      STARTUP = ticks to wait after EN before converting
//    0x010 CHEN    RW  [NUM_CH-1:0] channel enable mask
//    0x014 WDCTRL  RW  [0] EN  [10:8] CH
//    0x018 WD_LO   RW  [RES-1:0]
//    0x01C WD_HI   RW  [RES-1:0]
//    0x020..0x3C DATAn RO  [RES-1:0] latest result  [31] NEW (cleared on read)
//    0x040 FIFO    RO  [15:0] data [18:16] ch [31] EMPTY; read pops
//    0x044 FSTAT   RO  [FIFO_AW:0] entries
//    0x050 TRIGCFG RW  [2:0] SRC (trigger input)  [5:4] EDGE: bit0 rising, bit1 falling
//                      (reset: SRC 0, rising). Used when CTRL.EXT_TRIG_EN = 1.
//                      Writing TRIGCFG never produces a false edge (1 clk mask).
//    0x054 OVSCFG  RW  [2:0] OVS: every channel is converted 2^OVS times and
//                      averaged (clamped to OVS_MAX). Change only while idle.
//    0x058 TESTCFG RW  [0] TEST_EN: comparator replaced by (TESTCODE >= DAC); the
//                      conversion result must then equal TESTCODE
//    0x05C TESTCODE RW [RES-1:0]
//    0xF00 ID      RO  [31:16]=0x4144 'AD' [15:8]=RES [7:0]=NUM_CH
//    0xF04 CAP     RO  [7:0]=FIFO_AW [8]=CMP_SYNC [9]=HAS_FIFO [10]=HAS_TEST
//                      [11]=RES_PIPE [14:12]=OVS_MAX [19:16]=NUM_TRIG
//
//  Notes       : - Byte strobes are honoured (other byte lanes keep their value).
//                - Unmapped / unaligned address, write to RO, DATAn >= NUM_CH
//                  -> PSLVERR. No wait states.
//                - Triggers (START / external edge) are queued (1 deep) and
//                  cleared when EN = 0. A trigger while CHEN = 0 is dropped
//                  (BUSY can never get stuck): write CHEN before START.
//                - FIFO full: the NEWEST sample is dropped and OVR is set.
//                - reg_rdata/reg_err are pure functions of the address (regif
//                  samples them in the APB setup phase); every side effect
//                  (NEW clear, FIFO pop) hangs on reg_rd instead.
//
//  Changes 1.4 : start-up delay is a down counter with a registered READY (no wide
//                compare in the enable path); RES_PIPE; with CMP_SYNC = 1 the tick
//                divider is clamped to >= 2 in hardware (a smaller DIV can no longer
//                corrupt results); simulation-only protocol checks (chk_err).
//  Changes 1.3 : trigger ignored when no channel is enabled; TRIGCFG write cannot
//                create a false edge. No other behavioural change.
//  Changes 1.2 : trigger matrix (NUM_TRIG, TRIGCFG), oversampling/averaging
//                (OVS_MAX, OVSCFG, nexa_adc_avg), digital self-test (HAS_TEST),
//                result stream port. Defaults keep the 1.1 behaviour.
//  Changes 1.1 : tick uses a down counter; sequencer no longer duplicates the
//                result registers; HAS_FIFO; register images + named bit fields.
//                Software-visible behaviour is unchanged except CAP[9].
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_apb_adc #(
    parameter NUM_CH   = 4,
    parameter RES      = 12,
    parameter FIFO_AW  = 3,
    parameter HAS_FIFO = 1,
    parameter CMP_SYNC = 1,
    parameter NUM_TRIG = 1,
    parameter OVS_MAX  = 0,
    parameter HAS_TEST = 1,
    parameter RES_PIPE = 0
) (
    input  wire            clk,
    input  wire            rst_n,

    // APB slave
    input  wire            psel,
    input  wire            penable,
    input  wire            pwrite,
    input  wire [11:0]     paddr,
    input  wire [31:0]     pwdata,
    input  wire [3:0]      pstrb,
    output wire [31:0]     prdata,
    output wire            pready,
    output wire            pslverr,

    // analog macro boundary
    output wire            adc_pd_o,   // 1 = macro powered down
    output wire            adc_smp_o,  // 1 = S/H tracks input
    output wire [2:0]      adc_ch_o,   // input mux select
    output wire [RES-1:0]  adc_dac_o,  // CDAC trial code
    input  wire            adc_cmp_i,  // comparator (1: vin >= dac)

    input  wire [NUM_TRIG-1:0] ext_trig_i, // external triggers (async ok)

    // result stream (1-clk pulse per final result): for DMA / NPU / logic
    output wire            stream_vld_o,
    output wire [2:0]      stream_ch_o,
    output wire [RES-1:0]  stream_data_o,

    output wire            irq_o
);

    //==========================================================================
    // Constants
    //==========================================================================
    localparam CH_W = 3;

    // register offsets
    localparam [11:0] A_CTRL   = 12'h000,
                      A_STATUS = 12'h004,
                      A_IRQEN  = 12'h008,
                      A_CLKCFG = 12'h00C,
                      A_CHEN   = 12'h010,
                      A_WDCTRL = 12'h014,
                      A_WDLO   = 12'h018,
                      A_WDHI   = 12'h01C,
                      A_FIFO   = 12'h040,
                      A_FSTAT  = 12'h044,
                      A_TRIGCFG  = 12'h050,
                      A_OVSCFG   = 12'h054,
                      A_TESTCFG  = 12'h058,
                      A_TESTCODE = 12'h05C,
                      A_ID     = 12'hF00,
                      A_CAP    = 12'hF04;

    // field positions
    localparam CTRL_EN = 0, CTRL_CONT = 1, CTRL_EXT = 2, CTRL_START = 3, CTRL_FIFO = 4;
    localparam ST_EOS  = 0, ST_OVR = 1, ST_WDLO = 2, ST_WDHI = 3,
               ST_BUSY = 8, ST_EMPTY = 9, ST_READY = 10;
    localparam IE_W    = 5;                       // IRQ_EN / source width
    localparam DATA_NEW = 31;

    // sized copies of the parameters (a part-select avoids the 32 -> N bit
    // truncation warning of the plain assignment)
    localparam [7:0] CAP_NCH = NUM_CH[7:0];
    localparam [7:0] CAP_RES = RES[7:0];
    localparam [7:0] CAP_FAW = FIFO_AW[7:0];
    localparam [2:0] CAP_OVS = OVS_MAX[2:0];
    localparam [3:0] CAP_TRG = NUM_TRIG[3:0];
    localparam [2:0] OVS_V   = OVS_MAX[2:0];
    localparam [3:0] NCH_L   = NUM_CH[3:0];
    localparam [FIFO_AW:0] FIFO_DEPTH = {1'b1, {FIFO_AW{1'b0}}};

    //==========================================================================
    // Signals
    //==========================================================================
    // register interface
    wire        reg_wr, reg_rd, reg_pwrite;
    wire [11:0] reg_addr;
    wire [31:0] reg_wdata;
    wire [3:0]  reg_wstrb;
    reg  [31:0] reg_rdata;
    reg         reg_err;

    // configuration
    reg                en_q, cont_q, ext_en_q, fifo_en_q;
    reg  [IE_W-1:0]    irqen_q;
    reg  [7:0]         div_q, su_q;
    reg  [3:0]         smp_q;
    reg  [NUM_CH-1:0]  chen_q;
    reg                wd_en_q;
    reg  [CH_W-1:0]    wd_ch_q;
    reg  [RES-1:0]     wd_lo_q, wd_hi_q;
    reg  [2:0]         trg_src_q;
    reg  [1:0]         trg_edg_q;
    reg  [2:0]         ovs_q;
    reg                test_en_q;
    reg  [RES-1:0]     test_code_q;

    // status / results
    reg                eos_q, ovr_q, wdlo_q, wdhi_q;
    reg  [NUM_CH*RES-1:0] dat_q;                  // channel k at [k*RES +: RES]
    reg  [NUM_CH-1:0]  new_q;

    // control flow
    reg  [7:0]         su_left_q;          // start-up ticks still to wait
    reg                ready_q;            // registered "su_left_q == 0"
    reg                pend_q;
    reg                ext_d_q;
    reg                irq_q;

    // engine
    wire               tick, accept;
    wire               seq_start, sar_busy, sar_done, seq_busy;
    wire [RES-1:0]     sar_data;
    wire [CH_W-1:0]    seq_ch;
    wire               res_vld, eos_w;                           // raw conversions
    // first/last flags are consumed only by the averaging stage (OVS_MAX > 0)
    // verilator lint_off UNUSEDSIGNAL
    wire               res_first, res_last;
    // verilator lint_on UNUSEDSIGNAL
    wire [CH_W-1:0]    res_ch;
    wire [RES-1:0]     res_data;
    wire               pr_vld, pr_eos, pr_busy;                 // final results
    wire [CH_W-1:0]    pr_ch;
    wire [RES-1:0]     pr_data;
    wire [2:0]         ovs_eff;
    wire [RES-1:0]     sar_dac;
    wire               cmp_in;
    wire               wdg_lo_w, wdg_hi_w;
    wire [NUM_TRIG-1:0] trg_s;

    // FIFO
    wire                 fifo_vld;
    wire [RES+CH_W-1:0]  fifo_head;
    wire [FIFO_AW:0]     fifo_cnt;

    //==========================================================================
    // APB front-end
    //==========================================================================
    nexa_apb_regif u_regif (
        .clk(clk), .rst_n(rst_n),
        .psel(psel), .penable(penable), .pwrite(pwrite),
        .paddr(paddr), .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata), .pready(pready), .pslverr(pslverr),
        .reg_wr(reg_wr), .reg_rd(reg_rd), .reg_pwrite(reg_pwrite),
        .reg_addr(reg_addr), .reg_wdata(reg_wdata), .reg_wstrb(reg_wstrb),
        .reg_rdata(reg_rdata), .reg_err(reg_err)
    );

    wire [31:0] sm = {{8{reg_wstrb[3]}}, {8{reg_wstrb[2]}},
                      {8{reg_wstrb[1]}}, {8{reg_wstrb[0]}}};

    // byte-lane merge: lanes with strobe = 0 keep their old value
    function [31:0] mrg;
        input [31:0] o;
        input [31:0] n;
        input [31:0] m;
        begin
            mrg = (o & ~m) | (n & m);
        end
    endfunction

    //==========================================================================
    // Address decode
    //==========================================================================
    wire        is_data  = (reg_addr[11:5] == 7'h01) && (reg_addr[1:0] == 2'b00);
    wire [2:0]  data_idx = reg_addr[4:2];
    wire        data_ok  = is_data && ({1'b0, data_idx} < NCH_L);

    wire wr_ctrl   = reg_wr && (reg_addr == A_CTRL);
    wire wr_status = reg_wr && (reg_addr == A_STATUS);
    wire wr_irqen  = reg_wr && (reg_addr == A_IRQEN);
    wire wr_clkcfg = reg_wr && (reg_addr == A_CLKCFG);
    wire wr_chen   = reg_wr && (reg_addr == A_CHEN);
    wire wr_wdctrl = reg_wr && (reg_addr == A_WDCTRL);
    wire wr_wdlo   = reg_wr && (reg_addr == A_WDLO);
    wire wr_wdhi   = reg_wr && (reg_addr == A_WDHI);
    wire wr_trigcfg  = reg_wr && (reg_addr == A_TRIGCFG);
    wire wr_ovscfg   = reg_wr && (reg_addr == A_OVSCFG);
    wire wr_testcfg  = reg_wr && (reg_addr == A_TESTCFG);
    wire wr_testcode = reg_wr && (reg_addr == A_TESTCODE);
    wire rd_data   = reg_rd && data_ok;
    wire rd_fifo   = reg_rd && (reg_addr == A_FIFO);

    //==========================================================================
    // Register images (one place defines the bit layout of each register;
    // used for readback and as the "old value" of the byte-lane merge)
    //==========================================================================
    wire run_en  = en_q & ready_q;
    wire busy_w  = seq_busy | pend_q | pr_busy;

    reg [31:0] ctrl_r, status_r, irqen_r, clkcfg_r, chen_r, wdctrl_r, wdlo_r, wdhi_r;
    reg [31:0] trigcfg_r, ovscfg_r, testcfg_r, testcode_r;

    always @* begin
        ctrl_r = 32'd0;
        ctrl_r[CTRL_EN]   = en_q;
        ctrl_r[CTRL_CONT] = cont_q;
        ctrl_r[CTRL_EXT]  = ext_en_q;
        ctrl_r[CTRL_FIFO] = fifo_en_q;

        status_r = 32'd0;
        status_r[ST_EOS]   = eos_q;
        status_r[ST_OVR]   = ovr_q;
        status_r[ST_WDLO]  = wdlo_q;
        status_r[ST_WDHI]  = wdhi_q;
        status_r[ST_BUSY]  = busy_w;
        status_r[ST_EMPTY] = ~fifo_vld;
        status_r[ST_READY] = run_en;

        irqen_r = 32'd0;
        irqen_r[IE_W-1:0] = irqen_q;

        clkcfg_r = 32'd0;
        clkcfg_r[7:0]   = div_q;
        clkcfg_r[11:8]  = smp_q;
        clkcfg_r[23:16] = su_q;

        chen_r = 32'd0;
        chen_r[NUM_CH-1:0] = chen_q;

        wdctrl_r = 32'd0;
        wdctrl_r[0]    = wd_en_q;
        wdctrl_r[10:8] = wd_ch_q;

        wdlo_r = 32'd0;
        wdlo_r[RES-1:0] = wd_lo_q;

        wdhi_r = 32'd0;
        wdhi_r[RES-1:0] = wd_hi_q;

        trigcfg_r = 32'd0;
        trigcfg_r[2:0] = trg_src_q;
        trigcfg_r[5:4] = trg_edg_q;

        ovscfg_r = 32'd0;
        ovscfg_r[2:0] = ovs_q;

        testcfg_r = 32'd0;
        testcfg_r[0] = test_en_q;

        testcode_r = 32'd0;
        testcode_r[RES-1:0] = test_code_q;
    end

    // only the low bits of each merged value are used (the register width);
    // the unused upper bits are intentional
    // verilator lint_off UNUSEDSIGNAL
    wire [31:0] w_ctrl   = mrg(ctrl_r,   reg_wdata, sm);
    wire [31:0] w_irqen  = mrg(irqen_r,  reg_wdata, sm);
    wire [31:0] w_clkcfg = mrg(clkcfg_r, reg_wdata, sm);
    wire [31:0] w_chen   = mrg(chen_r,   reg_wdata, sm);
    wire [31:0] w_wdctrl = mrg(wdctrl_r, reg_wdata, sm);
    wire [31:0] w_wdlo   = mrg(wdlo_r,   reg_wdata, sm);
    wire [31:0] w_wdhi   = mrg(wdhi_r,   reg_wdata, sm);
    wire [31:0] w_trigcfg  = mrg(trigcfg_r,  reg_wdata, sm);
    wire [31:0] w_ovscfg   = mrg(ovscfg_r,   reg_wdata, sm);
    wire [31:0] w_testcfg  = mrg(testcfg_r,  reg_wdata, sm);
    wire [31:0] w_testcode = mrg(testcode_r, reg_wdata, sm);
    // verilator lint_on UNUSEDSIGNAL

    wire sw_trig = wr_ctrl && reg_wstrb[0] && reg_wdata[CTRL_START];

    //==========================================================================
    // Configuration registers
    //==========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            en_q      <= 1'b0;
            cont_q    <= 1'b0;
            ext_en_q  <= 1'b0;
            fifo_en_q <= 1'b0;
            irqen_q   <= {IE_W{1'b0}};
            div_q     <= 8'd3;
            smp_q     <= 4'd2;
            su_q      <= 8'd4;
            chen_q    <= {NUM_CH{1'b0}};
            wd_en_q   <= 1'b0;
            wd_ch_q   <= {CH_W{1'b0}};
            wd_lo_q   <= {RES{1'b0}};
            wd_hi_q   <= {RES{1'b1}};
            trg_src_q <= 3'd0;
            trg_edg_q <= 2'b01;                 // rising edge
            ovs_q     <= 3'd0;
            test_en_q <= 1'b0;
            test_code_q <= {RES{1'b0}};
        end else begin
            if (wr_ctrl) begin
                en_q      <= w_ctrl[CTRL_EN];
                cont_q    <= w_ctrl[CTRL_CONT];
                ext_en_q  <= w_ctrl[CTRL_EXT];
                fifo_en_q <= w_ctrl[CTRL_FIFO];
            end
            if (wr_irqen)  irqen_q <= w_irqen[IE_W-1:0];
            if (wr_clkcfg) begin
                div_q <= w_clkcfg[7:0];
                smp_q <= w_clkcfg[11:8];
                su_q  <= w_clkcfg[23:16];
            end
            if (wr_chen)   chen_q  <= w_chen[NUM_CH-1:0];
            if (wr_wdctrl) begin
                wd_en_q <= w_wdctrl[0];
                wd_ch_q <= w_wdctrl[10:8];
            end
            if (wr_wdlo)   wd_lo_q <= w_wdlo[RES-1:0];
            if (wr_wdhi)   wd_hi_q <= w_wdhi[RES-1:0];
            if (wr_trigcfg) begin
                trg_src_q <= w_trigcfg[2:0];
                trg_edg_q <= w_trigcfg[5:4];
            end
            if (wr_ovscfg) ovs_q   <= w_ovscfg[2:0];
            if (HAS_TEST != 0) begin
                if (wr_testcfg)  test_en_q   <= w_testcfg[0];
                if (wr_testcode) test_code_q <= w_testcode[RES-1:0];
            end
        end
    end

    //==========================================================================
    // Clock enable, start-up delay, trigger queue
    //==========================================================================
    // CMP_SYNC = 1 needs a tick period of at least 3 clk (div >= 2): enforce it
    // here so a too-small DIV written by software cannot corrupt a conversion.
    // CLKCFG still reads back what was written.
    wire       div_small = (div_q[7:1] == 7'd0);
    wire [7:0] div_eff   = ((CMP_SYNC != 0) && div_small) ? 8'd2 : div_q;

    nexa_adc_tick #(.DIV_W(8)) u_tick (
        .clk(clk), .rst_n(rst_n), .en_i(en_q), .div_i(div_eff), .tick_o(tick)
    );

    // start-up delay: while EN = 0 the counter follows STARTUP; after EN rises it
    // counts down one per tick. The zero detect is registered, so the (high
    // fan-out) engine enable is just en_q & ready_q.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            su_left_q <= 8'd0;
            ready_q   <= 1'b0;
        end else begin
            ready_q <= (su_left_q == 8'd0);
            if (!en_q)                              su_left_q <= su_q;
            else if (tick && (su_left_q != 8'd0))   su_left_q <= su_left_q - 8'd1;
        end
    end

    // external triggers: synchronise every input, then pick one
    genvar g;
    generate
        for (g = 0; g < NUM_TRIG; g = g + 1) begin : g_trg
            nexa_cdc_sync #(.WIDTH(1), .STAGES(2)) u_sync (
                .clk(clk), .rst_n(rst_n), .d_i(ext_trig_i[g]), .q_o(trg_s[g])
            );
        end
    endgenerate

    reg     trg_sel;
    integer t;
    always @* begin
        trg_sel = 1'b0;
        for (t = 0; t < NUM_TRIG; t = t + 1)
            if (trg_src_q == t[2:0]) trg_sel = trg_s[t];     // SRC >= NUM_TRIG -> 0
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) ext_d_q <= 1'b0;
        else        ext_d_q <= trg_sel;
    end

    // after a TRIGCFG write the selected level may jump to another input's
    // level: mask edge detection for that one cycle (ext_d_q re-aligns itself)
    reg trg_hold_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) trg_hold_q <= 1'b0;
        else        trg_hold_q <= wr_trigcfg;
    end

    wire trg_rise = trg_sel & ~ext_d_q;
    wire trg_fall = ~trg_sel & ext_d_q;
    wire ext_edge = ext_en_q & ~trg_hold_q &
                    ((trg_rise & trg_edg_q[0]) | (trg_fall & trg_edg_q[1]));

    // pending request: set by START or an external edge, cleared when the
    // sequencer takes it or when EN = 0 (a START written together with EN=1
    // survives, a START written while EN stays 0 does not). Nothing is queued
    // while no channel is enabled, so BUSY cannot stay high forever.
    wire any_ch = |chen_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)                    pend_q <= 1'b0;
        else if (!en_q && !sw_trig)    pend_q <= 1'b0;
        else                           pend_q <= ((pend_q & ~accept) | sw_trig | ext_edge) & any_ch;
    end

    //==========================================================================
    // ADC engine
    //==========================================================================
    assign ovs_eff = (ovs_q > OVS_V) ? OVS_V : ovs_q;

    nexa_adc_seq #(.NUM_CH(NUM_CH), .CH_W(CH_W), .RES(RES), .OVS_MAX(OVS_MAX)) u_seq (
        .clk(clk), .rst_n(rst_n),
        .en_i(run_en), .cont_i(cont_q), .trig_i(pend_q), .chen_i(chen_q),
        .ovs_i(ovs_eff),
        .start_o(seq_start), .busy_i(sar_busy), .done_i(sar_done),
        .data_i(sar_data), .ch_o(seq_ch),
        .accept_o(accept), .busy_o(seq_busy),
        .res_vld_o(res_vld), .res_first_o(res_first), .res_last_o(res_last),
        .res_ch_o(res_ch), .res_data_o(res_data),
        .eos_o(eos_w)
    );

    nexa_adc_sar #(.RES(RES), .CMP_SYNC(CMP_SYNC)) u_sar (
        .clk(clk), .rst_n(rst_n),
        .en_i(run_en), .tick_i(tick), .start_i(seq_start), .smp_i(smp_q),
        .smp_o(adc_smp_o), .dac_o(sar_dac), .cmp_i(cmp_in),
        .busy_o(sar_busy), .done_o(sar_done), .data_o(sar_data)
    );

    assign adc_pd_o  = ~en_q;
    assign adc_ch_o  = seq_ch;
    assign adc_dac_o = sar_dac;

    // digital self-test: the comparator is replaced by (TESTCODE >= DAC), so a
    // conversion must return exactly TESTCODE. Exercises SAR, sequencer, FIFO
    // and APB without any analog macro (bring-up / production test).
    generate
        if (HAS_TEST != 0) begin : g_test
            assign cmp_in = test_en_q ? (test_code_q >= sar_dac) : adc_cmp_i;
        end else begin : g_notest
            assign cmp_in = adc_cmp_i;
        end
    endgenerate

    //==========================================================================
    // Oversampling (optional): raw conversions -> averaged results
    //==========================================================================
    generate
        if (OVS_MAX != 0) begin : g_ovs
            nexa_adc_avg #(.RES(RES), .CH_W(CH_W), .OVS_MAX(OVS_MAX)) u_avg (
                .clk(clk), .rst_n(rst_n), .ovs_i(ovs_eff),
                .vld_i(res_vld), .first_i(res_first), .last_i(res_last),
                .ch_i(res_ch), .data_i(res_data), .eos_i(eos_w),
                .vld_o(pr_vld), .ch_o(pr_ch), .data_o(pr_data),
                .eos_o(pr_eos), .busy_o(pr_busy)
            );
        end else if (RES_PIPE != 0) begin : g_rawq
            // one register stage: results one clock later, EOS delayed the same,
            // BUSY covers the stage so DATA is valid when BUSY drops
            reg             pv_q, pe_q;
            reg [CH_W-1:0]  pch_q;
            reg [RES-1:0]   pdat_q;
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    pv_q   <= 1'b0;
                    pe_q   <= 1'b0;
                    pch_q  <= {CH_W{1'b0}};
                    pdat_q <= {RES{1'b0}};
                end else begin
                    pv_q <= res_vld;
                    pe_q <= eos_w;
                    if (res_vld) begin
                        pch_q  <= res_ch;
                        pdat_q <= res_data;
                    end
                end
            end
            assign pr_vld  = pv_q;
            assign pr_ch   = pch_q;
            assign pr_data = pdat_q;
            assign pr_eos  = pe_q;
            assign pr_busy = pv_q | pe_q;
        end else begin : g_raw
            assign pr_vld  = res_vld;
            assign pr_ch   = res_ch;
            assign pr_data = res_data;
            assign pr_eos  = eos_w;
            assign pr_busy = 1'b0;
        end
    endgenerate

    assign stream_vld_o  = pr_vld;
    assign stream_ch_o   = pr_ch;
    assign stream_data_o = pr_data;

    nexa_adc_wdog #(.RES(RES), .CH_W(CH_W)) u_wdog (
        .clk(clk), .rst_n(rst_n),
        .en_i(wd_en_q), .ch_sel_i(wd_ch_q), .lo_i(wd_lo_q), .hi_i(wd_hi_q),
        .vld_i(pr_vld), .ch_i(pr_ch), .data_i(pr_data),
        .lo_o(wdg_lo_w), .hi_o(wdg_hi_w)
    );

    //==========================================================================
    // Result FIFO (optional)
    //==========================================================================
    wire fifo_full = fifo_cnt[FIFO_AW];
    wire fifo_push = pr_vld & fifo_en_q & ~fifo_full;
    // pop only if the CPU really saw a valid word in the setup phase
    // (prdata is registered in regif at setup, bit 31 = EMPTY)
    wire fifo_pop  = rd_fifo & ~prdata[31];

    generate
        if (HAS_FIFO != 0) begin : g_fifo
            nexa_sync_fifo #(.DATA_W(RES+CH_W), .ADDR_W(FIFO_AW)) u_fifo (
                .clk(clk), .rst_n(rst_n),
                .wr_en_i(fifo_push), .wr_data_i({pr_ch, pr_data}),
                .rd_ready_i(fifo_pop), .rd_valid_o(fifo_vld),
                .rd_data_o(fifo_head), .count_o(fifo_cnt)
            );
        end else begin : g_nofifo
            assign fifo_vld  = 1'b0;
            assign fifo_head = {(RES+CH_W){1'b0}};
            assign fifo_cnt  = {(FIFO_AW+1){1'b0}};
        end
    endgenerate

    wire [CH_W-1:0] fifo_ch    = fifo_head[RES+CH_W-1:RES];

    //==========================================================================
    // Sticky status + per-channel result registers
    //==========================================================================
    integer k;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            eos_q  <= 1'b0;
            ovr_q  <= 1'b0;
            wdlo_q <= 1'b0;
            wdhi_q <= 1'b0;
            new_q  <= {NUM_CH{1'b0}};
            dat_q  <= {(NUM_CH*RES){1'b0}};
        end else begin
            // clears first, sets after (a set in the same cycle wins)
            if (wr_status && reg_wstrb[0]) begin
                if (reg_wdata[ST_EOS])  eos_q  <= 1'b0;
                if (reg_wdata[ST_OVR])  ovr_q  <= 1'b0;
                if (reg_wdata[ST_WDLO]) wdlo_q <= 1'b0;
                if (reg_wdata[ST_WDHI]) wdhi_q <= 1'b0;
            end
            for (k = 0; k < NUM_CH; k = k + 1)
                if (rd_data && (data_idx == k[2:0])) new_q[k] <= 1'b0;

            if (pr_eos)                             eos_q  <= 1'b1;
            if (pr_vld && fifo_en_q && fifo_full)   ovr_q  <= 1'b1;
            if (wdg_lo_w)                           wdlo_q <= 1'b1;
            if (wdg_hi_w)                           wdhi_q <= 1'b1;
            if (pr_vld) begin
                for (k = 0; k < NUM_CH; k = k + 1)
                    if (pr_ch == k[CH_W-1:0]) begin
                        dat_q[k*RES +: RES] <= pr_data;
                        new_q[k]            <= 1'b1;
                    end
            end
        end
    end

    //==========================================================================
    // Interrupt (registered, level). Bit order = IRQ_EN bit order.
    //==========================================================================
    wire [IE_W-1:0] irq_src = {fifo_vld, wdhi_q, wdlo_q, ovr_q, eos_q};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) irq_q <= 1'b0;
        else        irq_q <= |(irq_src & irqen_q);
    end

    assign irq_o = irq_q;

    //==========================================================================
    // Read mux: pure function of reg_addr / reg_pwrite (see Notes)
    //==========================================================================
    // NEW flag of the addressed channel (loop mux: never indexes past NUM_CH-1)
    reg     new_sel;
    integer q;
    always @* begin
        new_sel = 1'b0;
        for (q = 0; q < NUM_CH; q = q + 1)
            if (data_idx == q[2:0]) new_sel = new_q[q];
    end

    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;
        if (is_data) begin
            if (data_ok) begin
                reg_rdata[RES-1:0]   = dat_q[data_idx*RES +: RES];
                reg_rdata[DATA_NEW]  = new_sel;
                reg_err              = reg_pwrite;
            end else begin
                reg_err = 1'b1;
            end
        end else begin
            case (reg_addr)
                A_CTRL:   reg_rdata = ctrl_r;
                A_STATUS: reg_rdata = status_r;
                A_IRQEN:  reg_rdata = irqen_r;
                A_CLKCFG: reg_rdata = clkcfg_r;
                A_CHEN:   reg_rdata = chen_r;
                A_WDCTRL: reg_rdata = wdctrl_r;
                A_WDLO:   reg_rdata = wdlo_r;
                A_WDHI:   reg_rdata = wdhi_r;
                A_TRIGCFG:  reg_rdata = trigcfg_r;
                A_OVSCFG:   reg_rdata = ovscfg_r;
                A_TESTCFG:  reg_rdata = testcfg_r;
                A_TESTCODE: reg_rdata = testcode_r;
                A_FIFO: begin
                    reg_err = reg_pwrite;
                    if (fifo_vld) begin
                        reg_rdata[RES-1:0] = fifo_head[RES-1:0];
                        reg_rdata[18:16] = fifo_ch;
                    end else begin
                        reg_rdata[31]    = 1'b1;           // EMPTY
                    end
                end
                A_FSTAT: begin
                    reg_rdata[FIFO_AW:0] = fifo_cnt;
                    reg_err              = reg_pwrite;
                end
                A_ID: begin
                    reg_rdata[31:16] = 16'h4144;           // 'AD'
                    reg_rdata[15:8]  = CAP_RES;
                    reg_rdata[7:0]   = CAP_NCH;
                    reg_err          = reg_pwrite;
                end
                A_CAP: begin
                    reg_rdata[7:0]   = CAP_FAW;
                    reg_rdata[8]     = (CMP_SYNC != 0);
                    reg_rdata[9]     = (HAS_FIFO != 0);
                    reg_rdata[10]    = (HAS_TEST != 0);
                    reg_rdata[11]    = (RES_PIPE != 0);
                    reg_rdata[14:12] = CAP_OVS;
                    reg_rdata[19:16] = CAP_TRG;
                    reg_err          = reg_pwrite;
                end
                default:  reg_err = 1'b1;
            endcase
        end
    end

    //==========================================================================
    // Simulation-only protocol checks (ignored by synthesis). chk_err counts
    // violations; the testbench reads it at the end.
    //==========================================================================
`ifndef SYNTHESIS
    integer        chk_err;
    reg [CH_W-1:0] ch_d_q;
    initial chk_err = 0;

    // high from one clock after reset release; avoids using rst_n synchronously
    reg chk_rdy_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) chk_rdy_q <= 1'b0;
        else        chk_rdy_q <= 1'b1;
    end

    always @(posedge clk) begin
        ch_d_q <= seq_ch;
        if (chk_rdy_q) begin
            // analog contract: the input mux must not move while S/H tracks
            if (adc_smp_o && (seq_ch !== ch_d_q)) begin
                chk_err <= chk_err + 1;
                $display("[%0t] nexa_apb_adc ASSERT: adc_ch_o changed during the sample window", $time);
            end
            if (fifo_cnt > FIFO_DEPTH) begin
                chk_err <= chk_err + 1;
                $display("[%0t] nexa_apb_adc ASSERT: FIFO count beyond its depth", $time);
            end
            if (ovs_eff > OVS_V) begin
                chk_err <= chk_err + 1;
                $display("[%0t] nexa_apb_adc ASSERT: oversampling beyond OVS_MAX", $time);
            end
        end
    end
`endif

    //==========================================================================
    // Parameter sanity (simulation only)
    //==========================================================================
`ifndef SYNTHESIS
    initial begin
        if (NUM_CH < 1 || NUM_CH > 8)    $display("nexa_apb_adc: ERROR NUM_CH must be 1..8");
        if (RES < 8 || RES > 16)         $display("nexa_apb_adc: ERROR RES must be 8..16");
        if (FIFO_AW < 1 || FIFO_AW > 10) $display("nexa_apb_adc: ERROR FIFO_AW must be 1..10");
        if (NUM_TRIG < 1 || NUM_TRIG > 8) $display("nexa_apb_adc: ERROR NUM_TRIG must be 1..8");
        if (OVS_MAX < 0 || OVS_MAX > 7)   $display("nexa_apb_adc: ERROR OVS_MAX must be 0..7");
    end
`endif

endmodule
