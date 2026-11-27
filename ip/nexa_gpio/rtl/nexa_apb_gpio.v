//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_apb_gpio.v
//  Module      : nexa_apb_gpio
//  Description : APB GPIO + boot-mode pins (APB slot 4, base 0x4000_4000).
//                Pad-neutral: separate i / o / oe / pull signals, no inout.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Notes       : Register map (word offsets, 32-bit, byte strobes honoured):
//                0x00 DATA_IN    RO   synchronised pin level
//                0x04 DATA_OUT   RW   output latch
//                0x08 DATA_SET   W1S  (read = DATA_OUT)
//                0x0C DATA_CLR   W1C  (read = DATA_OUT)
//                0x10 DATA_TOG   W1T  (read = DATA_OUT)
//                0x14 DIR        RW   1 = output (drives gpio_oe_o)
//                0x18 PULL_UP    RW   -> gpio_pu_o
//                0x1C PULL_DN    RW   -> gpio_pd_o
//                0x20 INT_EN     RW
//                0x24 INT_TYPE   RW   1 = edge, 0 = level
//                0x28 INT_POL    RW   1 = rising / high, 0 = falling / low
//                0x2C INT_BOTH   RW   1 = both edges (edge type only)
//                0x30 INT_STAT   R/W1C edge: sticky, level: live
//                0x34 INT_MASKED RO   INT_STAT & INT_EN
//                0x40 BOOT_MODE  RO   latched boot pins
//                0x44 BOOT_RAW   RO   live boot pins
//                0x48 BOOT_STAT  RO   [0] ready, [1] timeout
//                0x4C CAP        RO   [7:0] NUM_GPIO, [15:8] BOOT_W,
//                                     [31:16] 0x4750 ("GP")
//                Bits >= NUM_GPIO read 0 and ignore writes.
//                Write to RO or access to an unmapped offset -> PSLVERR.
//                Reset state is SAFE: all pins input, no pulls, no interrupts.
//                INT_STAT is a RAW status: use INT_MASKED to find real sources.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_apb_gpio #(
    parameter NUM_GPIO            = 16,        // 1..32
    parameter BOOT_W              = 2,         // 1..8
    parameter SYNC_STAGES         = 2,         // >= 2
    parameter [NUM_GPIO-1:0] OUT_RESET = {NUM_GPIO{1'b0}},
    parameter [NUM_GPIO-1:0] DIR_RESET = {NUM_GPIO{1'b0}},   // 0 = input
    parameter [NUM_GPIO-1:0] PU_RESET  = {NUM_GPIO{1'b0}},
    parameter [NUM_GPIO-1:0] PD_RESET  = {NUM_GPIO{1'b0}},
    parameter BOOT_STABLE_CYCLES  = 16,
    parameter BOOT_TIMEOUT_CYCLES = 65536,     // 0 = disabled
    parameter [BOOT_W-1:0] BOOT_DEFAULT = {BOOT_W{1'b0}}
) (
    input  wire                 clk,
    input  wire                 rst_n,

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

    // GPIO pads (connect to the pad ring)
    input  wire [NUM_GPIO-1:0]  gpio_i,
    output wire [NUM_GPIO-1:0]  gpio_o,
    output wire [NUM_GPIO-1:0]  gpio_oe_o,
    output wire [NUM_GPIO-1:0]  gpio_pu_o,
    output wire [NUM_GPIO-1:0]  gpio_pd_o,

    // boot pads
    input  wire [BOOT_W-1:0]    boot_pin_i,
    output wire [BOOT_W-1:0]    boot_mode_o,   // -> nexa_bus_top.boot_mode_i
    output wire                 boot_ready_o,  // optional CPU reset release

    // interrupt -> PLIC
    output wire                 irq_o
);

`ifndef SYNTHESIS
    initial begin
        if (NUM_GPIO < 1 || NUM_GPIO > 32) $display("nexa_apb_gpio: NUM_GPIO must be 1..32");
        if (BOOT_W   < 1 || BOOT_W   > 8)  $display("nexa_apb_gpio: BOOT_W must be 1..8");
    end
`endif

    //--------------------------------------------------------------------------
    // APB front-end
    //--------------------------------------------------------------------------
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

    //--------------------------------------------------------------------------
    // Register offsets (word index = addr[11:2])
    //--------------------------------------------------------------------------
    localparam [9:0] A_DATA_IN    = 10'h000,
                     A_DATA_OUT   = 10'h001,
                     A_DATA_SET   = 10'h002,
                     A_DATA_CLR   = 10'h003,
                     A_DATA_TOG   = 10'h004,
                     A_DIR        = 10'h005,
                     A_PULL_UP    = 10'h006,
                     A_PULL_DN    = 10'h007,
                     A_INT_EN     = 10'h008,
                     A_INT_TYPE   = 10'h009,
                     A_INT_POL    = 10'h00A,
                     A_INT_BOTH   = 10'h00B,
                     A_INT_STAT   = 10'h00C,
                     A_INT_MASKED = 10'h00D,
                     A_BOOT_MODE  = 10'h010,
                     A_BOOT_RAW   = 10'h011,
                     A_BOOT_STAT  = 10'h012,
                     A_CAP        = 10'h013;

    localparam [7:0] CAP_NG = NUM_GPIO;
    localparam [7:0] CAP_BW = BOOT_W;

    //--------------------------------------------------------------------------
    // Write helpers
    //--------------------------------------------------------------------------
    wire [31:0] strb_mask = {{8{reg_wstrb[3]}}, {8{reg_wstrb[2]}},
                             {8{reg_wstrb[1]}}, {8{reg_wstrb[0]}}};
    wire [31:0] wd_m      = reg_wdata & strb_mask;           // bits being written

    wire [9:0]  widx = reg_addr[11:2];
    wire        wr_data_out = reg_wr && (widx == A_DATA_OUT);
    wire        wr_data_set = reg_wr && (widx == A_DATA_SET);
    wire        wr_data_clr = reg_wr && (widx == A_DATA_CLR);
    wire        wr_data_tog = reg_wr && (widx == A_DATA_TOG);
    wire        wr_dir      = reg_wr && (widx == A_DIR);
    wire        wr_pu       = reg_wr && (widx == A_PULL_UP);
    wire        wr_pd       = reg_wr && (widx == A_PULL_DN);
    wire        wr_int_en   = reg_wr && (widx == A_INT_EN);
    wire        wr_int_type = reg_wr && (widx == A_INT_TYPE);
    wire        wr_int_pol  = reg_wr && (widx == A_INT_POL);
    wire        wr_int_both = reg_wr && (widx == A_INT_BOTH);
    wire        wr_int_stat = reg_wr && (widx == A_INT_STAT);

    //--------------------------------------------------------------------------
    // Registers
    //--------------------------------------------------------------------------
    reg [NUM_GPIO-1:0] out_q, dir_q, pu_q, pd_q;
    reg [NUM_GPIO-1:0] ien_q, ity_q, ipol_q, iboth_q;

    // read-modify-write with byte strobes, truncated to NUM_GPIO
    wire [31:0] out_x   = out_q,   dir_x   = dir_q,   pu_x   = pu_q,   pd_x = pd_q;
    wire [31:0] ien_x   = ien_q,   ity_x   = ity_q,   ipol_x = ipol_q, iboth_x = iboth_q;

    wire [31:0] out_n   = (out_x   & ~strb_mask) | wd_m;
    wire [31:0] dir_n   = (dir_x   & ~strb_mask) | wd_m;
    wire [31:0] pu_n    = (pu_x    & ~strb_mask) | wd_m;
    wire [31:0] pd_n    = (pd_x    & ~strb_mask) | wd_m;
    wire [31:0] ien_n   = (ien_x   & ~strb_mask) | wd_m;
    wire [31:0] ity_n   = (ity_x   & ~strb_mask) | wd_m;
    wire [31:0] ipol_n  = (ipol_x  & ~strb_mask) | wd_m;
    wire [31:0] iboth_n = (iboth_x & ~strb_mask) | wd_m;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            out_q   <= OUT_RESET;
            dir_q   <= DIR_RESET;
            pu_q    <= PU_RESET;
            pd_q    <= PD_RESET;
            ien_q   <= {NUM_GPIO{1'b0}};
            ity_q   <= {NUM_GPIO{1'b0}};
            ipol_q  <= {NUM_GPIO{1'b0}};
            iboth_q <= {NUM_GPIO{1'b0}};
        end else begin
            if      (wr_data_out) out_q <= out_n[NUM_GPIO-1:0];
            else if (wr_data_set) out_q <= out_q |  wd_m[NUM_GPIO-1:0];
            else if (wr_data_clr) out_q <= out_q & ~wd_m[NUM_GPIO-1:0];
            else if (wr_data_tog) out_q <= out_q ^  wd_m[NUM_GPIO-1:0];

            if (wr_dir)      dir_q   <= dir_n  [NUM_GPIO-1:0];
            if (wr_pu)       pu_q    <= pu_n   [NUM_GPIO-1:0];
            if (wr_pd)       pd_q    <= pd_n   [NUM_GPIO-1:0];
            if (wr_int_en)   ien_q   <= ien_n  [NUM_GPIO-1:0];
            if (wr_int_type) ity_q   <= ity_n  [NUM_GPIO-1:0];
            if (wr_int_pol)  ipol_q  <= ipol_n [NUM_GPIO-1:0];
            if (wr_int_both) iboth_q <= iboth_n[NUM_GPIO-1:0];
        end
    end

    assign gpio_o    = out_q;
    assign gpio_oe_o = dir_q;
    assign gpio_pu_o = pu_q;
    assign gpio_pd_o = pd_q;

    //--------------------------------------------------------------------------
    // GPIO bank (sync + interrupt)
    //--------------------------------------------------------------------------
    wire [NUM_GPIO-1:0] din_w;
    wire [NUM_GPIO-1:0] int_stat_w;
    wire [NUM_GPIO-1:0] int_clr_w = wr_int_stat ? wd_m[NUM_GPIO-1:0]
                                                : {NUM_GPIO{1'b0}};

    nexa_gpio_bank #(.NUM_GPIO(NUM_GPIO), .SYNC_STAGES(SYNC_STAGES)) u_bank (
        .clk(clk), .rst_n(rst_n),
        .gpio_i(gpio_i),
        .int_en_i(ien_q), .int_type_i(ity_q), .int_pol_i(ipol_q),
        .int_both_i(iboth_q), .int_clr_i(int_clr_w),
        .din_o(din_w), .int_stat_o(int_stat_w), .irq_o(irq_o)
    );

    //--------------------------------------------------------------------------
    // Boot-mode pins
    //--------------------------------------------------------------------------
    wire [BOOT_W-1:0] boot_raw_w;
    wire              boot_tmo_w;

    nexa_boot_mode #(
        .BOOT_W(BOOT_W), .SYNC_STAGES(SYNC_STAGES),
        .STABLE_CYCLES(BOOT_STABLE_CYCLES),
        .TIMEOUT_CYCLES(BOOT_TIMEOUT_CYCLES),
        .DEFAULT_MODE(BOOT_DEFAULT)
    ) u_boot (
        .clk(clk), .rst_n(rst_n),
        .boot_pin_i(boot_pin_i),
        .boot_raw_o(boot_raw_w), .boot_mode_o(boot_mode_o),
        .boot_ready_o(boot_ready_o), .boot_timeout_o(boot_tmo_w)
    );

    //--------------------------------------------------------------------------
    // Read mux (combinational in reg_addr / reg_pwrite only: regif samples it
    // in the SETUP phase)
    //--------------------------------------------------------------------------
    wire [31:0] din_x    = din_w;
    wire [31:0] stat_x   = int_stat_w;
    wire [31:0] masked_x = int_stat_w & ien_q;
    wire [31:0] bmode_x  = boot_mode_o;
    wire [31:0] braw_x   = boot_raw_w;

    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;
        case (reg_addr[11:2])
            A_DATA_IN:    begin reg_rdata = din_x;     reg_err = reg_pwrite; end
            A_DATA_OUT,
            A_DATA_SET,
            A_DATA_CLR,
            A_DATA_TOG:   begin reg_rdata = out_x;                           end
            A_DIR:        begin reg_rdata = dir_x;                           end
            A_PULL_UP:    begin reg_rdata = pu_x;                            end
            A_PULL_DN:    begin reg_rdata = pd_x;                            end
            A_INT_EN:     begin reg_rdata = ien_x;                           end
            A_INT_TYPE:   begin reg_rdata = ity_x;                           end
            A_INT_POL:    begin reg_rdata = ipol_x;                          end
            A_INT_BOTH:   begin reg_rdata = iboth_x;                         end
            A_INT_STAT:   begin reg_rdata = stat_x;                          end
            A_INT_MASKED: begin reg_rdata = masked_x;  reg_err = reg_pwrite; end
            A_BOOT_MODE:  begin reg_rdata = bmode_x;   reg_err = reg_pwrite; end
            A_BOOT_RAW:   begin reg_rdata = braw_x;    reg_err = reg_pwrite; end
            A_BOOT_STAT:  begin reg_rdata = {30'd0, boot_tmo_w, boot_ready_o};
                                                       reg_err = reg_pwrite; end
            A_CAP:        begin reg_rdata = {16'h4750, CAP_BW, CAP_NG};
                                                       reg_err = reg_pwrite; end
            default:      begin reg_rdata = 32'd0;     reg_err = 1'b1;       end
        endcase
    end

endmodule
