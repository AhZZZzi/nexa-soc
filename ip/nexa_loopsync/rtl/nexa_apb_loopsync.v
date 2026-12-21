//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_apb_loopsync.v
//  Module      : nexa_apb_loopsync
//  Description : APB Loop-Sync & DRDY Trigger Controller (APB slot 18,
//                NEXA_APB_LOOPSYNC, 0x4001_2000).
//                Synchronises sensor DRDY / internal loop timer, triggers the
//                fast flight loop and sub-divided outer loops, monitors loop
//                latency and overrun, and drives PLIC IRQ.
//  Clock/Reset : clk / rst_n (async assert, active-low); single clock domain.
//  Version     : 1.0
//  Parameters  : CLK_HZ      system clock frequency (default 1 kHz period)
//                NUM_SRC     number of DRDY sources (1..4, default 2)
//                CNT_W       timer / timeout counter width (16..24, default 20)
//                LAT_W       latency profiler counter width (12..16, default 16)
//                HAS_PROF    1 = cycle latency & overrun profiler, 0 = omit
//                HAS_SUB_DIV 1 = 1:(SUB_DIV+1) sub-trigger divider, 0 = 1:1
//                HAS_LOOP    1 = internal trigger->done loopback, 0 = omit
//
//  Register map (word offsets from slot base, byte strobes honoured on RW)
//    0x000 CTRL        RW  [0] EN (0)  [2:1] MODE (0=INT, 1=EXT, 2=EXT+FAILOVER)
//                          [5:4] SRC_SEL  [6] POL (0=rise, 1=fall)  [7] LOOPBACK
//                      W1P [8] SW_TRIG  [9] CLR_STATS (self-clearing, reads 0)
//    0x004 STATUS      RO  [0] EN  [1] INFLIGHT  [2] FAILOVER_ACT
//                          [7:4] DRDY_SYNC_LIVE
//                      W1C [8] TRIG_EVT  [9] DONE_EVT  [10] SUB_EVT
//                          [11] OVR_ERR  [12] TMO_ERR
//    0x008 IRQ_EN      RW  [4:0] = {TMO_ERR, OVR_ERR, SUB_EVT, DONE_EVT, TRIG_EVT}
//    0x00C IRQ_MASKED  RO  masked interrupt bits
//    0x010 PERIOD      RW  [CNT_W-1:0] internal / failover period in clks - 1
//    0x014 TMO_CFG     RW  [CNT_W-1:0] DRDY watchdog limit in clks (0 = off)
//    0x018 HOLDOFF_CFG RW  [15:0] HOLDOFF clks, [23:16] SUB_DIV (1:(SUB_DIV+1))
//    0x01C LOOP_CNT    RO  [31:0] completed loop cycles (cleared by CLR_STATS)
//    0x020 LAT_STAT    RO  [15:0] LAST_LAT  [31:16] MAX_LAT (0 if HAS_PROF=0)
//    0x024 OVR_CNT     RO  [15:0] overrun count (0 if HAS_PROF=0)
//    0xF00 ID          RO  [31:16]=0x4C53 'LS', [15:8]=1 (minor), [7:0]=1 (major)
//    0xF04 CAP         RO  [7:0]=NUM_SRC, [15:8]=CNT_W, [23:16]=LAT_W,
//                          [24]=HAS_PROF, [25]=HAS_SUB_DIV, [26]=HAS_LOOP
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_apb_loopsync #(
    parameter CLK_HZ      = 50_000_000,
    parameter NUM_SRC     = 2,
    parameter CNT_W       = 20,
    parameter LAT_W       = 16,
    parameter HAS_PROF    = 1,
    parameter HAS_SUB_DIV = 1,
    parameter HAS_LOOP    = 1
) (
    input  wire               clk,
    input  wire               rst_n,

    // APB slave
    input  wire               psel,
    input  wire               penable,
    input  wire               pwrite,
    input  wire [11:0]        paddr,
    input  wire [31:0]        pwdata,
    input  wire [3:0]         pstrb,
    output wire [31:0]        prdata,
    output wire               pready,
    output wire               pslverr,

    // DRDY inputs & pipeline done pulse
    input  wire [NUM_SRC-1:0] drdy_i,
    input  wire               done_i,

    // Outputs -> hardware loops & PLIC
    output wire               loop_trig_o,
    output wire               sub_trig_o,
    output wire               irq_o
);

`ifndef SYNTHESIS
    initial begin
        if (NUM_SRC < 1 || NUM_SRC > 4)
            $display("nexa_apb_loopsync: NUM_SRC must be 1..4");
        if (CNT_W < 8 || CNT_W > 24)
            $display("nexa_apb_loopsync: CNT_W must be 8..24");
        if (LAT_W < 8 || LAT_W > 16)
            $display("nexa_apb_loopsync: LAT_W must be 8..16");
    end
`endif

    //==========================================================================
    // Constants
    //==========================================================================
    localparam integer PER_CALC = (CLK_HZ / 1000) - 1;
    localparam integer PER_MAX  = (1 << CNT_W) - 1;
    localparam [CNT_W-1:0] PER_RST = (PER_CALC <= 0) ? {{(CNT_W-1){1'b0}}, 1'b1} :
                                     ((PER_CALC > PER_MAX) ? PER_MAX[CNT_W-1:0] :
                                      PER_CALC[CNT_W-1:0]);

    localparam [11:0] A_CTRL        = 12'h000,
                      A_STATUS      = 12'h004,
                      A_IRQ_EN      = 12'h008,
                      A_IRQ_MASKED  = 12'h00C,
                      A_PERIOD      = 12'h010,
                      A_TMO_CFG     = 12'h014,
                      A_HOLDOFF_CFG = 12'h018,
                      A_LOOP_CNT    = 12'h01C,
                      A_LAT_STAT    = 12'h020,
                      A_OVR_CNT     = 12'h024,
                      A_ID          = 12'hF00,
                      A_CAP         = 12'hF04;

    localparam [31:0] IP_ID = 32'h4C53_0101; // 'LS' v1.1

    //==========================================================================
    // APB register interface
    //==========================================================================
    wire        reg_wr, reg_rd, reg_pwrite;
    wire [11:0] reg_addr;
    wire [31:0] reg_wdata;
    wire [3:0]  reg_be;
    reg  [31:0] reg_rdata;
    reg         reg_err;

    nexa_apb_regif #(
        .ADDR_W (12),
        .DATA_W (32)
    ) u_regif (
        .clk        (clk),
        .rst_n      (rst_n),
        .psel       (psel),
        .penable    (penable),
        .pwrite     (pwrite),
        .paddr      (paddr),
        .pwdata     (pwdata),
        .pstrb      (pstrb),
        .prdata     (prdata),
        .pready     (pready),
        .pslverr    (pslverr),
        .reg_wr     (reg_wr),
        .reg_rd     (reg_rd),
        .reg_pwrite (reg_pwrite),
        .reg_addr   (reg_addr),
        .reg_wdata  (reg_wdata),
        .reg_wstrb  (reg_be),
        .reg_rdata  (reg_rdata),
        .reg_err    (reg_err)
    );

    //==========================================================================
    // Registers
    //==========================================================================
    reg             en_q, pol_q, loop_q;
    reg [1:0]       mode_q, src_sel_q;
    reg [4:0]       irq_en_q, sticky_q;     // {tmo, ovr, sub, done, trig}
    reg [CNT_W-1:0] period_q, tmo_q;
    reg [15:0]      holdoff_q;
    reg [7:0]       sub_div_q;
    reg             sw_trig_q, clr_stats_q;
    reg             irq_q;

    wire            sw_trig_p   = reg_wr && (reg_addr == A_CTRL) && reg_be[1] && reg_wdata[8];
    wire            clr_stats_p = reg_wr && (reg_addr == A_CTRL) && reg_be[1] && reg_wdata[9];

    wire [NUM_SRC-1:0] drdy_sync_w;
    wire               inflight_w, failover_w;
    wire               trig_p, done_p, sub_p, ovr_p, tmo_p;
    wire [31:0]        loop_cnt_w;
    wire [LAT_W-1:0]   last_lat_w, max_lat_w;
    wire [15:0]        ovr_cnt_w;

    wire [4:0] irq_msk = sticky_q & irq_en_q;
    assign irq_o = irq_q;

    //==========================================================================
    // Core instance
    //==========================================================================
    nexa_loopsync_core #(
        .NUM_SRC     (NUM_SRC),
        .CNT_W       (CNT_W),
        .LAT_W       (LAT_W),
        .HAS_PROF    (HAS_PROF),
        .HAS_SUB_DIV (HAS_SUB_DIV),
        .HAS_LOOP    (HAS_LOOP)
    ) u_core (
        .clk         (clk),
        .rst_n       (rst_n),
        .en_i        (en_q),
        .mode_i      (mode_q),
        .src_sel_i   (src_sel_q),
        .pol_i       (pol_q),
        .loopback_i  (loop_q),
        .sw_trig_i   (sw_trig_q),
        .clr_stats_i (clr_stats_q),
        .period_i    (period_q),
        .tmo_i       (tmo_q),
        .holdoff_i   (holdoff_q),
        .sub_div_i   (sub_div_q),
        .drdy_i      (drdy_i),
        .done_i      (done_i),
        .loop_trig_o (loop_trig_o),
        .sub_trig_o  (sub_trig_o),
        .drdy_sync_o (drdy_sync_w),
        .inflight_o  (inflight_w),
        .failover_o  (failover_w),
        .trig_evt_o  (trig_p),
        .done_evt_o  (done_p),
        .sub_evt_o   (sub_p),
        .ovr_evt_o   (ovr_p),
        .tmo_evt_o   (tmo_p),
        .loop_cnt_o  (loop_cnt_w),
        .last_lat_o  (last_lat_w),
        .max_lat_o   (max_lat_w),
        .ovr_cnt_o   (ovr_cnt_w)
    );

    //==========================================================================
    // Read mux & PSLVERR
    //==========================================================================
    wire [15:0] last_lat_ext = {{(16-LAT_W){1'b0}}, last_lat_w};
    wire [15:0] max_lat_ext  = {{(16-LAT_W){1'b0}}, max_lat_w};
    wire [3:0]  drdy_ext     = {{(4-NUM_SRC){1'b0}}, drdy_sync_w};

    wire unused_apb_w = &{1'b0, reg_rd, reg_wdata[31:16], reg_be[3:2]};

    always @(*) begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;

        if (reg_addr[1:0] != 2'b00) begin
            reg_err = 1'b1;
        end else begin
            case (reg_addr)
                A_CTRL: begin
                    reg_rdata = {24'd0, (HAS_LOOP != 0) ? loop_q : 1'b0,
                                 pol_q, src_sel_q, 1'b0, mode_q, en_q};
                end
                A_STATUS: begin
                    reg_rdata = {19'd0, sticky_q,
                                 drdy_ext, 1'b0, failover_w, inflight_w, en_q};
                end
                A_IRQ_EN: reg_rdata = {27'd0, irq_en_q};
                A_IRQ_MASKED: begin
                    reg_rdata = {27'd0, irq_msk};
                    if (reg_pwrite) reg_err = 1'b1;
                end
                A_PERIOD:      reg_rdata = {{(32-CNT_W){1'b0}}, period_q};
                A_TMO_CFG:     reg_rdata = {{(32-CNT_W){1'b0}}, tmo_q};
                A_HOLDOFF_CFG: reg_rdata = {8'd0, (HAS_SUB_DIV != 0) ? sub_div_q : 8'd0, holdoff_q};
                A_LOOP_CNT: begin
                    reg_rdata = loop_cnt_w;
                    if (reg_pwrite) reg_err = 1'b1;
                end
                A_LAT_STAT: begin
                    reg_rdata = {max_lat_ext, last_lat_ext};
                    if (reg_pwrite) reg_err = 1'b1;
                end
                A_OVR_CNT: begin
                    reg_rdata = {16'd0, ovr_cnt_w};
                    if (reg_pwrite) reg_err = 1'b1;
                end
                A_ID: begin
                    reg_rdata = IP_ID;
                    if (reg_pwrite) reg_err = 1'b1;
                end
                A_CAP: begin
                    reg_rdata = {5'd0, (HAS_LOOP != 0), (HAS_SUB_DIV != 0), (HAS_PROF != 0),
                                 LAT_W[7:0], CNT_W[7:0], NUM_SRC[7:0]};
                    if (reg_pwrite) reg_err = 1'b1;
                end
                default: reg_err = 1'b1;
            endcase
        end
    end

    //==========================================================================
    // Register writes + sticky status + registered IRQ
    //==========================================================================
    wire [4:0] w1c_mask = (reg_wr && (reg_addr == A_STATUS) && reg_be[1])
                        ? reg_wdata[12:8] : 5'd0;

    reg [CNT_W-1:0] wr_mask_c;
    integer bi;
    always @(*) begin
        for (bi = 0; bi < CNT_W; bi = bi + 1)
            wr_mask_c[bi] = reg_be[bi / 8];
    end
    wire [CNT_W-1:0] period_next = (period_q & ~wr_mask_c) | (reg_wdata[CNT_W-1:0] & wr_mask_c);
    wire [CNT_W-1:0] tmo_next    = (tmo_q    & ~wr_mask_c) | (reg_wdata[CNT_W-1:0] & wr_mask_c);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            en_q        <= 1'b0;
            mode_q      <= 2'd0;
            src_sel_q   <= 2'd0;
            pol_q       <= 1'b0;
            loop_q      <= 1'b0;
            irq_en_q    <= 5'd0;
            sticky_q    <= 5'd0;
            period_q    <= PER_RST;
            tmo_q       <= {CNT_W{1'b0}};
            holdoff_q   <= 16'd0;
            sub_div_q   <= 8'd0;
            sw_trig_q   <= 1'b0;
            clr_stats_q <= 1'b0;
            irq_q       <= 1'b0;
        end else begin
            sticky_q    <= (sticky_q & ~w1c_mask) | {tmo_p, ovr_p, sub_p, done_p, trig_p};
            sw_trig_q   <= sw_trig_p;
            clr_stats_q <= clr_stats_p;
            irq_q       <= |irq_msk;

            if (reg_wr && !reg_err) begin
                case (reg_addr)
                    A_CTRL: begin
                        if (reg_be[0]) begin
                            en_q      <= reg_wdata[0];
                            mode_q    <= (reg_wdata[2:1] == 2'd3) ? 2'd2 : reg_wdata[2:1];
                            src_sel_q <= reg_wdata[5:4];
                            pol_q     <= reg_wdata[6];
                            if (HAS_LOOP != 0)
                                loop_q <= reg_wdata[7];
                        end
                    end
                    A_IRQ_EN: begin
                        if (reg_be[0]) irq_en_q <= reg_wdata[4:0];
                    end
                    A_PERIOD:  period_q <= period_next;
                    A_TMO_CFG: tmo_q    <= tmo_next;
                    A_HOLDOFF_CFG: begin
                        if (reg_be[0]) holdoff_q[7:0]  <= reg_wdata[7:0];
                        if (reg_be[1]) holdoff_q[15:8] <= reg_wdata[15:8];
                        if (reg_be[2] && (HAS_SUB_DIV != 0))
                            sub_div_q <= reg_wdata[23:16];
                    end
                    default: ;
                endcase
            end
        end
    end

endmodule
