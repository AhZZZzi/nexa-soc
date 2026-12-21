//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_apb_pwrclk.v
//  Module      : nexa_apb_pwrclk
//  Description : Power, Clock, PLL, and Reset Controller (APB slot 23,
//                0x4001_7000). Chip-independent, parameterised, ASIC/OpenLane
//                and FPGA portable:
//                  - Glitch-free clock gating bank (nexa_icg, HAS_ICG=0 bypass)
//                  - Tech-neutral PLL macro boundary + lock sync + LOL detect
//                    (omitted completely when HAS_PLL=0 to save ~37 FFs)
//                  - Glitch-free 2:1 clock mux (nexa_clk_mux2, HAS_CLK_MUX)
//                  - Multi-domain power sequencer (nexa_pwr_seq, HAS_PWR_SEQ)
//                  - Sticky reset cause tracker (POR, WDT, SW, DBG, PLL_LOL)
//                  - Glitch-free registered SW/WDT reset & per-domain resets
//                  - Wakeup edge detector & registered PLIC interrupt
//  Clock/Reset : clk / rst_n (POR-synchronised reset; survives SW/WDT resets)
//  Version     : 1.1
//  Parameters  : NUM_CLK      number of gated clock channels (1..16, default 16)
//                NUM_PD       number of power domains (1..4, default 4)
//                HAS_ICG      1 = instantiate latch-based ICGs, 0 = clk bypass
//                HAS_CLK_MUX  1 = instantiate glitch-free 2:1 mux, 0 = ref only
//                HAS_PLL      1 = expose external PLL lock/cfg, 0 = omit regs
//                HAS_PWR_SEQ  1 = instantiate UPF power sequencer, 0 = always on
//                HAS_SUB_RST  1 = per-domain SUB_RST FFs, 0 = omit (saves FFs)
//                RST_PULSE    soft/WDT reset pulse width in clks (default 8)
//                CLK_EN_RST   reset value of CLK_EN (default all-1)
//                PD_ON_RST    reset value of PWR_CTRL (default all-1)
//                PLL_CFG_RST  reset value of PLL_CFG
//
//  Register map (word offsets from slot base, byte strobes honoured on RW)
//    0x000 CTRL       RW  [0] PLL_EN  [1] PLL_BYPASS (rst=1)  [2] CLK_SEL
//                         [3] SLEEP_REQ  [4] SCAN_TEST_EN  [5] WDT_RST_EN
//    0x004 STATUS     RO  [0] PLL_LOCK_RAW  [1] PLL_LOCKED  [2] CLK_ACT_PLL
//                         [3] PWR_BUSY  [7:4] PD_ON  [11:8] PD_ISO
//                         [15:12] PD_RET  [16] SLEEP
//    0x008 CLK_EN     RW  [NUM_CLK-1:0] clock gate enables
//    0x00C CLK_STAT   RO  [NUM_CLK-1:0] effective enables (incl. wake_en_i)
//    0x010 PLL_CFG    RW  [31:0] PLL divider / range configuration -> pll_cfg_o
//    0x014 PWR_CTRL   RW  [NUM_PD-1:0] PD_REQ (1=ON,0=OFF)
//                         [16+NUM_PD-1:16] PD_RET_EN
//    0x018 PWR_DLY    RW  [7:0] SEQ_DLY (wait cycles per ISO/RET/SW step)
//    0x01C RST_CTRL   W   write 0xA55A0001 -> trigger SW reset pulse (reads 0)
//    0x020 RST_CAUSE  W1C [0] POR  [1] WDT  [2] SW  [3] DBG  [4] PLL_LOL
//    0x024 SUB_RST    RW  [NUM_CLK-1:0] active-high per-domain software reset
//    0x028 IRQ_EN     RW  [0] PLL_LOCK  [1] PLL_LOL  [2] PWR_DONE  [3] WAKE
//    0x02C IRQ_STAT   W1C [3:0] sticky interrupt flags
//    0x030 IRQ_MASKED RO  IRQ_STAT & IRQ_EN
//    0xF00 ID         RO  0x5043_0101 ('PC' v1.1)
//    0xF04 CAP        RO  [7:0]=NUM_CLK  [15:8]=NUM_PD  [16]=HAS_ICG
//                         [17]=HAS_CLK_MUX  [18]=HAS_PLL
//                         [19]=HAS_PWR_SEQ  [20]=HAS_SUB_RST
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_apb_pwrclk #(
    parameter NUM_CLK     = 16,
    parameter NUM_PD      = 4,
    parameter HAS_ICG     = 0,
    parameter HAS_CLK_MUX = 0,
    parameter HAS_PLL     = 1,
    parameter HAS_PWR_SEQ = 1,
    parameter HAS_SUB_RST = 1,
    parameter RST_PULSE   = 8,
    parameter [NUM_CLK-1:0] CLK_EN_RST  = {NUM_CLK{1'b1}},
    parameter [NUM_PD-1:0]  PD_ON_RST   = {NUM_PD{1'b1}},
    parameter [31:0]        PLL_CFG_RST = 32'h0001_0402
) (
    input  wire                clk,         // reference / APB clock (always-on)
    input  wire                rst_n,       // POR-synchronised active-low reset

    // APB slave
    input  wire                psel,
    input  wire                penable,
    input  wire                pwrite,
    input  wire [11:0]         paddr,
    input  wire [31:0]         pwdata,
    input  wire [3:0]          pstrb,
    output wire [31:0]         prdata,
    output wire                pready,
    output wire                pslverr,

    // PLL macro boundary (tech-neutral)
    input  wire                pll_clk_i,   // tie 1'b0 when HAS_CLK_MUX=0
    input  wire                pll_lock_i,  // tie 1'b1 when HAS_PLL=0
    output wire                pll_en_o,
    output wire                pll_bypass_o,
    output wire [31:0]         pll_cfg_o,

    // Main system clock & gated clocks
    output wire                sys_clk_o,
    input  wire [NUM_CLK-1:0]  wake_en_i,   // bus-activity clock-wake override
    output wire [NUM_CLK-1:0]  clk_en_o,
    output wire [NUM_CLK-1:0]  gclk_o,

    // Power domain boundary (UPF / external switches)
    input  wire [NUM_PD-1:0]   pwr_ack_i,
    output wire [NUM_PD-1:0]   pwr_sw_o,
    output wire [NUM_PD-1:0]   pwr_iso_o,
    output wire [NUM_PD-1:0]   pwr_ret_o,
    output wire [NUM_PD-1:0]   pd_on_o,

    // Reset inputs & outputs (all reset outputs come straight from flops)
    input  wire                wdt_rst_req_i,
    input  wire                dbg_sys_rst_i,
    input  wire                wake_evt_i,
    output wire                sw_rst_o,    // active-high stretched reset pulse
    output wire [NUM_CLK-1:0]  sub_rst_n_o, // glitch-free per-domain active-low reset
    output wire                sleep_o,

    // Interrupt -> PLIC
    output wire                irq_o
);

`ifndef SYNTHESIS
    initial begin
        if (NUM_CLK < 1 || NUM_CLK > 16) $display("nexa_apb_pwrclk: NUM_CLK must be 1..16");
        if (NUM_PD  < 1 || NUM_PD  > 4)  $display("nexa_apb_pwrclk: NUM_PD must be 1..4");
        if (RST_PULSE < 1 || RST_PULSE > 255) $display("nexa_apb_pwrclk: RST_PULSE must be 1..255");
    end
`endif

    //==========================================================================
    // Constants
    //==========================================================================
    localparam [31:0] SW_RST_KEY = 32'hA55A_0001;
    localparam [7:0]  CAP_NCLK   = NUM_CLK[7:0];
    localparam [7:0]  CAP_NPD    = NUM_PD[7:0];
    localparam        CAP_ICG    = (HAS_ICG     != 0);
    localparam        CAP_MUX    = (HAS_CLK_MUX != 0);
    localparam        CAP_PLL    = (HAS_PLL     != 0);
    localparam        CAP_PSEQ   = (HAS_PWR_SEQ != 0);
    localparam        CAP_SRST   = (HAS_SUB_RST != 0);
    localparam integer RST_CNT_W = (RST_PULSE > 1) ? $clog2(RST_PULSE + 1) : 1;

    localparam [11:0] A_CTRL       = 12'h000,
                      A_STATUS     = 12'h004,
                      A_CLK_EN     = 12'h008,
                      A_CLK_STAT   = 12'h00C,
                      A_PLL_CFG    = 12'h010,
                      A_PWR_CTRL   = 12'h014,
                      A_PWR_DLY    = 12'h018,
                      A_RST_CTRL   = 12'h01C,
                      A_RST_CAUSE  = 12'h020,
                      A_SUB_RST    = 12'h024,
                      A_IRQ_EN     = 12'h028,
                      A_IRQ_STAT   = 12'h02C,
                      A_IRQ_MASKED = 12'h030,
                      A_ID         = 12'hF00,
                      A_CAP        = 12'hF04;

    //==========================================================================
    // APB front-end (zero wait-state, registered PRDATA/PSLVERR)
    //==========================================================================
    wire        reg_wr, reg_pwrite;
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
        /* verilator lint_off PINCONNECTEMPTY */
        .reg_wr(reg_wr), .reg_rd(), .reg_pwrite(reg_pwrite),
        /* verilator lint_on PINCONNECTEMPTY */
        .reg_addr(reg_addr), .reg_wdata(reg_wdata), .reg_wstrb(reg_wstrb),
        .reg_rdata(reg_rdata), .reg_err(reg_err)
    );

    wire        addr_aligned = (reg_addr[1:0] == 2'b00);
    wire [11:0] addr_w       = {reg_addr[11:2], 2'b00};
    /* verilator lint_off UNUSEDSIGNAL */
    wire [15:0] wmask16      = {{8{reg_wstrb[1]}}, {8{reg_wstrb[0]}}};
    /* verilator lint_on UNUSEDSIGNAL */

    //==========================================================================
    // Synchronisers (wake, WDT/DBG edges, and optional PLL lock)
    //==========================================================================
    wire wake_sync;
    nexa_cdc_sync #(.WIDTH(1), .STAGES(2)) u_sync_wake (
        .clk(clk), .rst_n(rst_n), .d_i(wake_evt_i), .q_o(wake_sync)
    );

    reg wake_d, wdt_d, dbg_d;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wake_d <= 1'b0;
            wdt_d  <= 1'b0;
            dbg_d  <= 1'b0;
        end else begin
            wake_d <= wake_sync;
            wdt_d  <= wdt_rst_req_i;
            dbg_d  <= dbg_sys_rst_i;
        end
    end

    wire wake_rise = wake_sync     & ~wake_d;
    wire wdt_rise  = wdt_rst_req_i & ~wdt_d;
    wire dbg_rise  = dbg_sys_rst_i & ~dbg_d;

    //==========================================================================
    // Core control registers
    //==========================================================================
    reg                sleep_q, scan_en_q, wdt_rst_en_q;
    reg [NUM_CLK-1:0]  clk_en_q;
    reg [4:0]          rst_cause_q;
    reg [3:0]          irq_en_q, irq_stat_q;
    reg [RST_CNT_W-1:0] rst_cnt_q;
    reg                sw_rst_q;

    wire sw_rst_trig = reg_wr && addr_aligned && (addr_w == A_RST_CTRL) &&
                       (reg_wstrb == 4'hF) && (reg_wdata == SW_RST_KEY);
    wire rst_trig_w  = sw_rst_trig | (wdt_rst_en_q & wdt_rise);

    //==========================================================================
    // Optional PLL control & glitch-free clock mux (omitted when HAS_PLL=0)
    //==========================================================================
    wire        pll_en_w, pll_bypass_w, clk_sel_w;
    wire        pll_lock_sync, pll_locked_eff, pll_lock_rise, pll_lol_evt;
    wire [31:0] pll_cfg_w;

    generate
        if (HAS_PLL != 0) begin : g_pll
            reg        pll_en_q, pll_bypass_q, clk_sel_q, pll_lock_d;
            reg [31:0] pll_cfg_q;

            nexa_cdc_sync #(.WIDTH(1), .STAGES(2)) u_sync_lock (
                .clk(clk), .rst_n(rst_n), .d_i(pll_lock_i), .q_o(pll_lock_sync)
            );

            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    pll_en_q     <= 1'b0;
                    pll_bypass_q <= 1'b1;
                    clk_sel_q    <= 1'b0;
                    pll_lock_d   <= 1'b0;
                    pll_cfg_q    <= PLL_CFG_RST;
                end else begin
                    pll_lock_d <= pll_lock_sync;
                    if (reg_wr && addr_aligned) begin
                        case (addr_w)
                            A_CTRL: if (reg_wstrb[0]) begin
                                pll_en_q     <= reg_wdata[0];
                                pll_bypass_q <= reg_wdata[1];
                                clk_sel_q    <= reg_wdata[2];
                            end
                            A_PLL_CFG: begin
                                if (reg_wstrb[0]) pll_cfg_q[7:0]   <= reg_wdata[7:0];
                                if (reg_wstrb[1]) pll_cfg_q[15:8]  <= reg_wdata[15:8];
                                if (reg_wstrb[2]) pll_cfg_q[23:16] <= reg_wdata[23:16];
                                if (reg_wstrb[3]) pll_cfg_q[31:24] <= reg_wdata[31:24];
                            end
                            default: ;
                        endcase
                    end
                end
            end

            assign pll_en_w       = pll_en_q;
            assign pll_bypass_w   = pll_bypass_q;
            assign clk_sel_w      = clk_sel_q;
            assign pll_cfg_w      = pll_cfg_q;
            assign pll_locked_eff = pll_en_q & pll_lock_sync;
            assign pll_lock_rise  = pll_en_q &  pll_lock_sync & ~pll_lock_d;
            assign pll_lol_evt    = pll_en_q & ~pll_bypass_q  & ~pll_lock_sync & pll_lock_d;
        end else begin : g_no_pll
            /* verilator lint_off UNUSEDSIGNAL */
            wire _unused_pll = &{1'b0, pll_lock_i};
            /* verilator lint_on UNUSEDSIGNAL */
            assign pll_en_w       = 1'b0;
            assign pll_bypass_w   = 1'b1;
            assign clk_sel_w      = 1'b0;
            assign pll_cfg_w      = PLL_CFG_RST;
            assign pll_lock_sync  = 1'b1;
            assign pll_locked_eff = 1'b1;
            assign pll_lock_rise  = 1'b0;
            assign pll_lol_evt    = 1'b0;
        end
    endgenerate

    wire clk_sel_safe = CAP_PLL && pll_en_w && !pll_bypass_w && clk_sel_w && pll_locked_eff;
    wire clk_act_ref, clk_act_pll;

    nexa_clk_mux2 #(.HAS_CLK_MUX(HAS_CLK_MUX)) u_clk_mux (
        .rst_n(rst_n),
        .clk0_i(clk),
        .clk1_i(pll_clk_i),
        .sel_i(clk_sel_safe),
        .clk_o(sys_clk_o),
        .sel0_act_o(clk_act_ref),
        .sel1_act_o(clk_act_pll)
    );

    /* verilator lint_off UNUSEDSIGNAL */
    wire _unused_clk_act_ref = clk_act_ref;
    /* verilator lint_on UNUSEDSIGNAL */

    assign pll_en_o     = pll_en_w;
    assign pll_bypass_o = pll_bypass_w;
    assign pll_cfg_o    = pll_cfg_w;
    assign sleep_o      = sleep_q;

    //==========================================================================
    // Optional power domain sequencer (omitted when HAS_PWR_SEQ=0)
    //==========================================================================
    wire                pwr_busy_w, pwr_done_p;
    wire [NUM_PD-1:0]   pd_req_w, pd_ret_en_w;
    wire [7:0]          pwr_dly_w;

    generate
        if (HAS_PWR_SEQ != 0) begin : g_pwr_seq
            reg [NUM_PD-1:0] pd_req_q, pd_ret_en_q;
            reg [7:0]        pwr_dly_q;

            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    pd_req_q    <= PD_ON_RST;
                    pd_ret_en_q <= {NUM_PD{1'b0}};
                    pwr_dly_q   <= 8'd4;
                end else if (reg_wr && addr_aligned) begin
                    case (addr_w)
                        A_PWR_CTRL: begin
                            if (reg_wstrb[0]) pd_req_q    <= reg_wdata[NUM_PD-1:0];
                            if (reg_wstrb[2]) pd_ret_en_q <= reg_wdata[16+NUM_PD-1:16];
                        end
                        A_PWR_DLY: if (reg_wstrb[0]) pwr_dly_q <= reg_wdata[7:0];
                        default: ;
                    endcase
                end
            end

            nexa_pwr_seq #(.NUM_PD(NUM_PD), .PD_RST_ON(PD_ON_RST)) u_pwr_seq (
                .clk(clk), .rst_n(rst_n),
                .pd_req_i(pd_req_q), .pd_ret_en_i(pd_ret_en_q), .seq_dly_i(pwr_dly_q),
                .pwr_sw_o(pwr_sw_o), .pwr_iso_o(pwr_iso_o), .pwr_ret_o(pwr_ret_o),
                .pwr_ack_i(pwr_ack_i),
                .pd_on_o(pd_on_o), .busy_o(pwr_busy_w), .done_pulse_o(pwr_done_p)
            );

            assign pd_req_w    = pd_req_q;
            assign pd_ret_en_w = pd_ret_en_q;
            assign pwr_dly_w   = pwr_dly_q;
        end else begin : g_no_pwr_seq
            /* verilator lint_off UNUSEDSIGNAL */
            wire _unused_ack = &{1'b0, pwr_ack_i};
            /* verilator lint_on UNUSEDSIGNAL */
            assign pwr_sw_o    = PD_ON_RST;
            assign pwr_iso_o   = ~PD_ON_RST;
            assign pwr_ret_o   = {NUM_PD{1'b0}};
            assign pd_on_o     = PD_ON_RST;
            assign pwr_busy_w  = 1'b0;
            assign pwr_done_p  = 1'b0;
            assign pd_req_w    = PD_ON_RST;
            assign pd_ret_en_w = {NUM_PD{1'b0}};
            assign pwr_dly_w   = 8'd0;
        end
    endgenerate

    //==========================================================================
    // Glitch-free clock gating bank & registered per-domain resets
    //==========================================================================
    wire [NUM_CLK-1:0] clk_en_eff = clk_en_q | wake_en_i;
    assign clk_en_o = clk_en_eff;

    wire [NUM_CLK-1:0] sub_rst_w;
    reg  [NUM_CLK-1:0] sub_rst_n_q;

    generate
        if (HAS_SUB_RST != 0) begin : g_sub_rst
            reg [NUM_CLK-1:0] sub_rst_q;
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) sub_rst_q <= {NUM_CLK{1'b0}};
                else if (reg_wr && addr_aligned && (addr_w == A_SUB_RST)) begin
                    sub_rst_q <= (sub_rst_q & ~wmask16[NUM_CLK-1:0]) |
                                 (reg_wdata[NUM_CLK-1:0] & wmask16[NUM_CLK-1:0]);
                end
            end
            assign sub_rst_w = sub_rst_q;
        end else begin : g_no_sub_rst
            assign sub_rst_w = {NUM_CLK{1'b0}};
        end
    endgenerate

    wire rst_active_nxt = rst_trig_w || (rst_cnt_q > {{(RST_CNT_W-1){1'b0}}, 1'b1});
    wire [NUM_CLK-1:0] sub_rst_nxt = (reg_wr && addr_aligned && (addr_w == A_SUB_RST) && CAP_SRST)
                                   ? ((sub_rst_w & ~wmask16[NUM_CLK-1:0]) |
                                      (reg_wdata[NUM_CLK-1:0] & wmask16[NUM_CLK-1:0]))
                                   : sub_rst_w;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sw_rst_q    <= 1'b0;
            sub_rst_n_q <= {NUM_CLK{1'b0}};
        end else begin
            sw_rst_q    <= rst_active_nxt;
            sub_rst_n_q <= ~sub_rst_nxt & {NUM_CLK{~rst_active_nxt}};
        end
    end

    assign sw_rst_o    = sw_rst_q;
    assign sub_rst_n_o = sub_rst_n_q;

    genvar c;
    generate
        for (c = 0; c < NUM_CLK; c = c + 1) begin : g_clk_gate
            nexa_icg #(.HAS_ICG(HAS_ICG)) u_icg (
                .clk_i(sys_clk_o),
                .en_i(clk_en_eff[c]),
                .test_en_i(scan_en_q),
                .gclk_o(gclk_o[c])
            );
        end
    endgenerate

    //==========================================================================
    // Remaining register writes, reset stretcher, and sticky status
    //==========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sleep_q      <= 1'b0;
            scan_en_q    <= 1'b0;
            wdt_rst_en_q <= 1'b0;
            clk_en_q     <= CLK_EN_RST;
            rst_cause_q  <= 5'b00001;   // POR bit set out of hardware reset
            irq_en_q     <= 4'd0;
            irq_stat_q   <= 4'd0;
            rst_cnt_q    <= {RST_CNT_W{1'b0}};
        end else begin
            // Soft/WDT reset pulse countdown
            if (rst_trig_w)                        rst_cnt_q <= RST_PULSE[RST_CNT_W-1:0];
            else if (rst_cnt_q != {RST_CNT_W{1'b0}}) rst_cnt_q <= rst_cnt_q - {{(RST_CNT_W-1){1'b0}}, 1'b1};

            // Reset cause W1C + hardware set
            if (reg_wr && addr_aligned && (addr_w == A_RST_CAUSE) && reg_wstrb[0]) begin
                rst_cause_q <= rst_cause_q & ~reg_wdata[4:0];
            end
            if (wdt_rise)    rst_cause_q[1] <= 1'b1;
            if (sw_rst_trig) rst_cause_q[2] <= 1'b1;
            if (dbg_rise)    rst_cause_q[3] <= 1'b1;
            if (pll_lol_evt) rst_cause_q[4] <= 1'b1;

            // Sticky IRQ flags W1C + event set
            if (reg_wr && addr_aligned && (addr_w == A_IRQ_STAT) && reg_wstrb[0]) begin
                irq_stat_q <= irq_stat_q & ~reg_wdata[3:0];
            end
            if (pll_lock_rise) irq_stat_q[0] <= 1'b1;
            if (pll_lol_evt)   irq_stat_q[1] <= 1'b1;
            if (pwr_done_p)    irq_stat_q[2] <= 1'b1;
            if (wake_rise)     irq_stat_q[3] <= 1'b1;

            if (reg_wr && addr_aligned) begin
                case (addr_w)
                    A_CTRL: if (reg_wstrb[0]) begin
                        sleep_q      <= reg_wdata[3];
                        scan_en_q    <= reg_wdata[4];
                        wdt_rst_en_q <= reg_wdata[5];
                    end
                    A_CLK_EN: begin
                        clk_en_q <= (clk_en_q & ~wmask16[NUM_CLK-1:0]) |
                                    (reg_wdata[NUM_CLK-1:0] & wmask16[NUM_CLK-1:0]);
                    end
                    A_IRQ_EN: begin
                        if (reg_wstrb[0]) irq_en_q <= reg_wdata[3:0];
                    end
                    default: ;
                endcase
            end
        end
    end

    // Registered interrupt output -> PLIC
    wire [3:0] irq_masked_w = irq_stat_q & irq_en_q;
    reg        irq_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) irq_q <= 1'b0;
        else        irq_q <= |irq_masked_w;
    end
    assign irq_o = irq_q;

    //==========================================================================
    // Combinational read mux & error decode
    //==========================================================================
    wire [15:0] clk_en_u16   = {{(16-NUM_CLK){1'b0}}, clk_en_q};
    wire [15:0] clk_stat_u16 = {{(16-NUM_CLK){1'b0}}, clk_en_eff};
    wire [15:0] sub_rst_u16  = {{(16-NUM_CLK){1'b0}}, sub_rst_w};
    wire [3:0]  pd_on_u4     = {{(4-NUM_PD){1'b0}}, pd_on_o};
    wire [3:0]  pd_iso_u4    = {{(4-NUM_PD){1'b0}}, pwr_iso_o};
    wire [3:0]  pd_ret_u4    = {{(4-NUM_PD){1'b0}}, pwr_ret_o};
    wire [3:0]  pd_req_u4    = {{(4-NUM_PD){1'b0}}, pd_req_w};
    wire [3:0]  pd_reten_u4  = {{(4-NUM_PD){1'b0}}, pd_ret_en_w};

    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;

        if (!addr_aligned) begin
            reg_err = 1'b1;
        end else begin
            case (addr_w)
                A_CTRL:     reg_rdata = {26'd0, wdt_rst_en_q, scan_en_q, sleep_q,
                                         clk_sel_w, pll_bypass_w, pll_en_w};
                A_STATUS: begin
                    reg_rdata = {15'd0, sleep_q, pd_ret_u4, pd_iso_u4, pd_on_u4,
                                 pwr_busy_w, clk_act_pll, pll_locked_eff, pll_lock_sync};
                    reg_err   = reg_pwrite;
                end
                A_CLK_EN:   reg_rdata = {16'd0, clk_en_u16};
                A_CLK_STAT: begin
                    reg_rdata = {16'd0, clk_stat_u16};
                    reg_err   = reg_pwrite;
                end
                A_PLL_CFG:  reg_rdata = pll_cfg_w;
                A_PWR_CTRL: reg_rdata = {12'd0, pd_reten_u4, 12'd0, pd_req_u4};
                A_PWR_DLY:  reg_rdata = {24'd0, pwr_dly_w};
                A_RST_CTRL: reg_rdata = 32'd0;
                A_RST_CAUSE:reg_rdata = {27'd0, rst_cause_q};
                A_SUB_RST:  reg_rdata = {16'd0, sub_rst_u16};
                A_IRQ_EN:   reg_rdata = {28'd0, irq_en_q};
                A_IRQ_STAT: reg_rdata = {28'd0, irq_stat_q};
                A_IRQ_MASKED: begin
                    reg_rdata = {28'd0, irq_masked_w};
                    reg_err   = reg_pwrite;
                end
                A_ID: begin
                    reg_rdata = 32'h5043_0101;
                    reg_err   = reg_pwrite;
                end
                A_CAP: begin
                    reg_rdata = {11'd0, CAP_SRST, CAP_PSEQ, CAP_PLL, CAP_MUX,
                                 CAP_ICG, CAP_NPD, CAP_NCLK};
                    reg_err   = reg_pwrite;
                end
                default: reg_err = 1'b1;
            endcase
        end
    end

    /* verilator lint_off UNUSEDSIGNAL */
    wire _unused_reg = &{1'b0, reg_wdata[31:16], reg_wstrb[3:2]};
    /* verilator lint_on UNUSEDSIGNAL */

endmodule
