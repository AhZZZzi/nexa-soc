//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_apb_timer.v
//  Module      : nexa_apb_timer
//  Description : Multi-channel APB timer (APB slot 1, base 0x4000_1000).
//                Technology-neutral IEEE 1364-2001 Verilog, fully parameterised,
//                packed-vector storage (portable across all sim/synth/ASIC PD
//                tools), registered outputs for clean hierarchical STA.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.1
//  Notes       : Register map (per channel c = 0..NUM_CH-1, stride 0x20):
//                c*0x20 + 0x00  CTRL      RW     [0] EN  [1] MODE  [2] IRQ_EN
//                c*0x20 + 0x04  STATUS    R/W1C  [0] TC (terminal count sticky)
//                c*0x20 + 0x08  PRESCALER RW     [PSC_W-1:0] divider (N+1 clks)
//                c*0x20 + 0x0C  COMPARE   RW     [WIDTH-1:0] compare match
//                c*0x20 + 0x10  RELOAD    RW     [WIDTH-1:0] auto-reload value
//                c*0x20 + 0x14  COUNTER   RW     read = current count,
//                                                write = load counter
//                c*0x20 + 0x18, 0x1C      reserved -> PSLVERR
//
//                Global registers:
//                0xF00  IRQ_AGG   RO  bit c = STATUS[c].TC & CTRL[c].IRQ_EN
//                0xF04  CAP       RO  [7:0] NUM_CH, [15:8] WIDTH, [31:16] 0x544D ("TM")
//                0xF08  CAP2      RO  [7:0] PSC_W, [31:8] 0
//
//                Byte strobes (pstrb) are honoured on all RW registers.
//                Write to RO or access to unmapped offset -> PSLVERR.
//                All outputs (prdata, pslverr, irq_o, ch_irq_o, tc_o) are
//                registered for glitch-free ASIC physical design.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_apb_timer #(
    parameter NUM_CH = 4,          // number of timer channels, 1..16
    parameter WIDTH  = 32,         // counter width, 8..32
    parameter PSC_W  = WIDTH       // prescaler width, 1..32
) (
    input  wire              clk,
    input  wire              rst_n,

    // APB slave
    input  wire              psel,
    input  wire              penable,
    input  wire              pwrite,
    input  wire [11:0]       paddr,
    input  wire [31:0]       pwdata,
    input  wire [3:0]        pstrb,
    output wire [31:0]       prdata,
    output wire              pready,
    output wire              pslverr,

    // interrupts & hardware tick pulses (all registered)
    output wire              irq_o,       // aggregated IRQ -> CPU / PLIC
    output wire [NUM_CH-1:0] ch_irq_o,    // per-channel IRQ -> PLIC
    output wire [NUM_CH-1:0] tc_o         // 1-cycle match pulse per channel
);

`ifndef SYNTHESIS
    initial begin
        if (NUM_CH < 1 || NUM_CH > 16) $display("nexa_apb_timer: NUM_CH must be 1..16");
        if (WIDTH  < 8 || WIDTH  > 32) $display("nexa_apb_timer: WIDTH must be 8..32");
        if (PSC_W  < 1 || PSC_W  > 32) $display("nexa_apb_timer: PSC_W must be 1..32");
    end
`endif

    //--------------------------------------------------------------------------
    // APB front-end (zero wait-state, registered PRDATA/PSLVERR)
    //--------------------------------------------------------------------------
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

    //--------------------------------------------------------------------------
    // Write strobe helpers
    //--------------------------------------------------------------------------
    /* verilator lint_off UNUSEDSIGNAL */
    wire [31:0] strb_mask = {{8{reg_wstrb[3]}}, {8{reg_wstrb[2]}},
                             {8{reg_wstrb[1]}}, {8{reg_wstrb[0]}}};
    wire [31:0] wd_m      = reg_wdata & strb_mask;
    /* verilator lint_on UNUSEDSIGNAL */

    //--------------------------------------------------------------------------
    // Address decode (word-aligned)
    //--------------------------------------------------------------------------
    wire        addr_aligned = (reg_addr[1:0] == 2'b00);
    wire [3:0]  ch_sel       = reg_addr[8:5];   // up to 16 channels (0x000..0x1FF)
    wire [2:0]  reg_sel      = reg_addr[4:2];

    localparam [2:0] R_CTRL      = 3'h0,
                     R_STATUS    = 3'h1,
                     R_PRESCALER = 3'h2,
                     R_COMPARE   = 3'h3,
                     R_RELOAD    = 3'h4,
                     R_COUNTER   = 3'h5;

    wire [9:0]  widx       = reg_addr[11:2];
    wire        is_irq_agg = addr_aligned && (widx == 10'h3C0); // 0xF00
    wire        is_cap     = addr_aligned && (widx == 10'h3C1); // 0xF04
    wire        is_cap2    = addr_aligned && (widx == 10'h3C2); // 0xF08
    wire        is_global  = is_irq_agg | is_cap | is_cap2;

    localparam [4:0] NUM_CH_5 = NUM_CH[4:0];
    wire        ch_valid   = addr_aligned && (reg_addr[11:9] == 3'b000) &&
                             ({1'b0, ch_sel} < NUM_CH_5);

    //--------------------------------------------------------------------------
    // Packed per-channel state (portable across all Verilog-2001 tools)
    //--------------------------------------------------------------------------
    reg  [NUM_CH*3-1:0]     ctrl_q;     // {irq_en, mode, en} per channel
    reg  [NUM_CH-1:0]       status_q;   // TC sticky flag per channel
    reg  [NUM_CH*PSC_W-1:0] psc_q;
    reg  [NUM_CH*WIDTH-1:0] cmp_q;
    reg  [NUM_CH*WIDTH-1:0] rld_q;

    wire [NUM_CH*WIDTH-1:0] cnt_w;
    wire [NUM_CH-1:0]       tc_w;

    // 32-bit zero-extended channel buses (avoids zero-width replication in Verilog-2001)
    wire [NUM_CH*32-1:0]    psc_ext_v;
    wire [NUM_CH*32-1:0]    cmp_ext_v;
    wire [NUM_CH*32-1:0]    rld_ext_v;
    wire [NUM_CH*32-1:0]    cnt_ext_v;

    //--------------------------------------------------------------------------
    // Channel instances
    //--------------------------------------------------------------------------
    genvar g;
    generate
        for (g = 0; g < NUM_CH; g = g + 1) begin : g_ch
            if (PSC_W == 32) begin : g_psc32
                assign psc_ext_v[g*32 +: 32] = psc_q[g*32 +: 32];
            end else begin : g_pscn
                assign psc_ext_v[g*32 +: 32] = {{(32-PSC_W){1'b0}}, psc_q[g*PSC_W +: PSC_W]};
            end

            if (WIDTH == 32) begin : g_w32
                assign cmp_ext_v[g*32 +: 32] = cmp_q[g*32 +: 32];
                assign rld_ext_v[g*32 +: 32] = rld_q[g*32 +: 32];
                assign cnt_ext_v[g*32 +: 32] = cnt_w[g*32 +: 32];
            end else begin : g_wn
                assign cmp_ext_v[g*32 +: 32] = {{(32-WIDTH){1'b0}}, cmp_q[g*WIDTH +: WIDTH]};
                assign rld_ext_v[g*32 +: 32] = {{(32-WIDTH){1'b0}}, rld_q[g*WIDTH +: WIDTH]};
                assign cnt_ext_v[g*32 +: 32] = {{(32-WIDTH){1'b0}}, cnt_w[g*WIDTH +: WIDTH]};
            end

            wire [2:0]       ctrl_n = reg_wstrb[0] ? reg_wdata[2:0] : ctrl_q[g*3 +: 3];
            wire [PSC_W-1:0] psc_n  = (psc_q[g*PSC_W +: PSC_W] & ~strb_mask[PSC_W-1:0]) | wd_m[PSC_W-1:0];
            wire [WIDTH-1:0] cmp_n  = (cmp_q[g*WIDTH +: WIDTH] & ~strb_mask[WIDTH-1:0]) | wd_m[WIDTH-1:0];
            wire [WIDTH-1:0] rld_n  = (rld_q[g*WIDTH +: WIDTH] & ~strb_mask[WIDTH-1:0]) | wd_m[WIDTH-1:0];
            wire [WIDTH-1:0] cnt_n  = (cnt_w[g*WIDTH +: WIDTH] & ~strb_mask[WIDTH-1:0]) | wd_m[WIDTH-1:0];

            wire        wr_this = reg_wr && ch_valid && (ch_sel == g[3:0]);
            wire        load_p  = wr_this && (reg_sel == R_COUNTER);
            wire        st_clr  = wr_this && (reg_sel == R_STATUS) && wd_m[0];

            nexa_timer_ch #(.WIDTH(WIDTH), .PSC_W(PSC_W)) u_ch (
                .clk        (clk),
                .rst_n      (rst_n),
                .en_i       (ctrl_q[g*3 + 0]),
                .mode_i     (ctrl_q[g*3 + 1]),
                .prescaler_i(psc_q[g*PSC_W +: PSC_W]),
                .compare_i  (cmp_q[g*WIDTH +: WIDTH]),
                .reload_i   (rld_q[g*WIDTH +: WIDTH]),
                .load_i     (load_p),
                .load_val_i (cnt_n),
                .counter_o  (cnt_w[g*WIDTH +: WIDTH]),
                .tc_o       (tc_w[g])
            );

            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    ctrl_q[g*3 +: 3]        <= 3'b000;
                    status_q[g]             <= 1'b0;
                    psc_q[g*PSC_W +: PSC_W] <= {PSC_W{1'b0}};
                    cmp_q[g*WIDTH +: WIDTH] <= {WIDTH{1'b1}};
                    rld_q[g*WIDTH +: WIDTH] <= {WIDTH{1'b0}};
                end else begin
                    // Coincident HW set + SW W1C: HW wins so no TC event is lost
                    status_q[g] <= (status_q[g] & ~st_clr) | tc_w[g];

                    if (wr_this) begin
                        case (reg_sel)
                            R_CTRL:      ctrl_q[g*3 +: 3]        <= ctrl_n;
                            R_PRESCALER: psc_q[g*PSC_W +: PSC_W] <= psc_n;
                            R_COMPARE:   cmp_q[g*WIDTH +: WIDTH] <= cmp_n;
                            R_RELOAD:    rld_q[g*WIDTH +: WIDTH] <= rld_n;
                            default:     ;
                        endcase
                    end
                end
            end
        end
    endgenerate

    //--------------------------------------------------------------------------
    // Interrupt outputs (registered, glitch-free)
    //--------------------------------------------------------------------------
    wire [NUM_CH-1:0] irq_pending_w;
    generate
        for (g = 0; g < NUM_CH; g = g + 1) begin : g_irq_m
            assign irq_pending_w[g] = status_q[g] & ctrl_q[g*3 + 2];
        end
    endgenerate

    reg [NUM_CH-1:0] ch_irq_q;
    reg              irq_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ch_irq_q <= {NUM_CH{1'b0}};
            irq_q    <= 1'b0;
        end else begin
            ch_irq_q <= irq_pending_w;
            irq_q    <= |irq_pending_w;
        end
    end

    assign ch_irq_o = ch_irq_q;
    assign irq_o    = irq_q;
    assign tc_o     = tc_w;

    //--------------------------------------------------------------------------
    // Read mux (combinational in reg_addr / reg_pwrite only for u_regif)
    //--------------------------------------------------------------------------
    localparam [7:0] CAP_NCH  = NUM_CH[7:0];
    localparam [7:0] CAP_WID  = WIDTH[7:0];
    localparam [7:0] CAP_PSCW = PSC_W[7:0];

    wire [31:0] irq_agg_ext;
    generate
        if (NUM_CH == 32) begin : g_agg32
            assign irq_agg_ext = irq_pending_w;
        end else begin : g_aggn
            assign irq_agg_ext = {{(32-NUM_CH){1'b0}}, irq_pending_w};
        end
    endgenerate

    reg [31:0] ch_rdata;
    reg        ch_err;
    integer    c;

    always @* begin
        ch_rdata = 32'd0;
        ch_err   = 1'b0;
        if (ch_valid) begin
            case (reg_sel)
                R_CTRL: begin
                    for (c = 0; c < NUM_CH; c = c + 1)
                        if (ch_sel == c[3:0])
                            ch_rdata = {29'd0, ctrl_q[c*3 +: 3]};
                end
                R_STATUS: begin
                    for (c = 0; c < NUM_CH; c = c + 1)
                        if (ch_sel == c[3:0])
                            ch_rdata = {31'd0, status_q[c]};
                end
                R_PRESCALER: begin
                    for (c = 0; c < NUM_CH; c = c + 1)
                        if (ch_sel == c[3:0])
                            ch_rdata = psc_ext_v[c*32 +: 32];
                end
                R_COMPARE: begin
                    for (c = 0; c < NUM_CH; c = c + 1)
                        if (ch_sel == c[3:0])
                            ch_rdata = cmp_ext_v[c*32 +: 32];
                end
                R_RELOAD: begin
                    for (c = 0; c < NUM_CH; c = c + 1)
                        if (ch_sel == c[3:0])
                            ch_rdata = rld_ext_v[c*32 +: 32];
                end
                R_COUNTER: begin
                    for (c = 0; c < NUM_CH; c = c + 1)
                        if (ch_sel == c[3:0])
                            ch_rdata = cnt_ext_v[c*32 +: 32];
                end
                default: ch_err = 1'b1;
            endcase
        end else if (!is_global) begin
            ch_err = 1'b1;
        end
    end

    always @* begin
        if (is_irq_agg) begin
            reg_rdata = irq_agg_ext;
            reg_err   = reg_pwrite;
        end else if (is_cap) begin
            reg_rdata = {16'h544D, CAP_WID, CAP_NCH};
            reg_err   = reg_pwrite;
        end else if (is_cap2) begin
            reg_rdata = {24'd0, CAP_PSCW};
            reg_err   = reg_pwrite;
        end else begin
            reg_rdata = ch_rdata;
            reg_err   = ch_err;
        end
    end

endmodule
