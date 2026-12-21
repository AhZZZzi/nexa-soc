//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_pwm.v
//  Module      : nexa_pwm
//  Description : Motor output stage, last block of the fast flight loop.
//                Takes the motor commands of the mixer (0..2047 per channel)
//                and drives N_CH ESC lines, each one in its own mode:
//                  MODE 0  off (line low)
//                  MODE 1  PWM   (servo / OneShot / Multishot timing)
//                  MODE 2  DShot (150 / 300 / 600 / 1200, optionally inverted)
//                The DShot frames and the PWM pulses are generated at a FIXED
//                rate by their own timers, independent of the loop timing, and
//                always carry the latest command, so an ESC never sees a gap
//                when the control loop jitters.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Sample bus  : in_valid_i (1-clock pulse) with in_data_i = {motor N-1 .. motor 0},
//                16 bits per motor (only 0..2047 is used, larger values are
//                limited). Same packing as the mixer output.
//  Safety      : every command is replaced by 0 (DShot: disarm frame, PWM: the
//                SAFE pulse width) when any of these is true, with no CPU involved:
//                  - EN = 0, or CTRL.SAFE = 1, or the pin safe_i = 1
//                  - the command stream went stale: no new sample for WDOG clocks
//                    (the control loop or the CPU hung); this check is skipped in
//                    manual mode. After reset the outputs are safe until the first
//                    sample arrives.
//  Registers   : APB slave, byte offsets
//                0x00 CTRL     [0] EN  [1] SAFE (force safe)  [2] MAN (use CMD regs)
//                0x04 STATUS   [0] SAFE_ACTIVE (RO, any cause)  [1] STALE (RO)
//                              [2] LATE: a DShot frame was skipped (W1C)
//                              [3] DSHOT_BUSY (RO)
//                0x08 FRAMES   DShot frames sent (RO, 16 bit)
//                0x0C WDOG     stale timeout in clocks, 0 = off (24 bit)
//                0x10 DS_BIT   clocks per DShot bit        0x14 DS_T0H  0x18 DS_T1H
//                0x1C DS_PER   clocks between DShot frames (20 bit)
//                0x20 PWM_PER  PWM period in clocks        0x24 PWM_MIN  0x28 PWM_MAX
//                0x2C PWM_SAFE pulse width when safe       (all 20 bit)
//                0x30 INFO     [7:0] version  [15:8] N_CH (RO)
//                0x40 + 4c     MODE[c]  [1:0] mode  [8] TLM request bit  [9] INV
//                0x80 + 4c     CMD[c]   manual command 0..2047 (MAN = 1)
//                0xC0 + 4c     LAST[c]  command in use now (RO)
//  Defaults    : (CLK_HZ = 50 MHz) DShot300 (bit 167 clocks, T0H 63, T1H 125), a frame
//                every 8 kHz, PWM 400 Hz with 1000..2000 us (50000..100000 clocks),
//                WDOG 20 ms, every channel OFF. DShot600 is DS_BIT = 83, T0H = 31,
//                T1H = 62.
//  Notes       : - DShot values: 0 = disarmed, 1..47 special commands (beep, ...),
//                  48..2047 throttle, which matches the mixer MINC default 48.
//                - Extension: bidirectional DShot (RPM replies) needs the lines as
//                  inputs after each frame; the transmit side already supports the
//                  inverted frames, the capture block will sit next to this one.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_pwm #(
    parameter N_CH   = 4,                    // 1 .. 8
    parameter CLK_HZ = 50_000_000            // only used for the register defaults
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

    // ---------------- motor command stream ----------------
    input  wire                 in_valid_i,
    input  wire [N_CH*16-1:0]   in_data_i,
    input  wire                 safe_i,           // 1 = force the safe output (failsafe)

    // ---------------- ESC lines ----------------
    output reg  [N_CH-1:0]      pin_o
);

    localparam [7:0]  VERSION = 8'd1;
    localparam [7:0]  INFO_N  = N_CH;

    localparam [15:0] DEF_BIT  = (CLK_HZ + 150000) / 300000;
    localparam [15:0] DEF_T0H  = (DEF_BIT * 3 + 4) / 8;
    localparam [15:0] DEF_T1H  = (DEF_BIT * 3 + 2) / 4;
    localparam [19:0] DEF_DSP  = CLK_HZ / 8000;
    localparam [19:0] DEF_PWMP = CLK_HZ / 400;
    localparam [19:0] DEF_MIN  = CLK_HZ / 1000;
    localparam [19:0] DEF_MAX  = CLK_HZ / 500;
    localparam [23:0] DEF_WD   = CLK_HZ / 50;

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

    //==========================================================================
    // state
    //==========================================================================
    reg         en_q, safe_q, man_q, late_q, stale_q;
    reg [23:0]  wd_q, wdcnt_q;
    reg [15:0]  dsbit_q, dst0_q, dst1_q, frames_q;
    reg [19:0]  dsper_q, pwmper_q, pwmmin_q, pwmmax_q, pwmsafe_q;
    reg [1:0]   mode_q [0:N_CH-1];
    reg         tlm_q  [0:N_CH-1];
    reg         inv_q  [0:N_CH-1];
    reg [10:0]  cmdm_q [0:N_CH-1];                 // manual command
    reg [10:0]  inl_q  [0:N_CH-1];                 // latest command from the stream

    integer i, i_pin, j, j_rd;

    //--------------------------------------------------------------------------
    // effective command
    //--------------------------------------------------------------------------
    wire stale_eff = stale_q & (wd_q != 24'd0) & ~man_q;
    wire safe_eff  = ~en_q | safe_q | safe_i | stale_eff;

    reg [N_CH*11-1:0] cmd_vec;
    reg [N_CH-1:0]    tlm_vec, inv_vec;
    always @* begin
        for (j = 0; j < N_CH; j = j + 1) begin
            cmd_vec[j*11 +: 11] = safe_eff ? 11'd0 : (man_q ? cmdm_q[j] : inl_q[j]);
            tlm_vec[j]          = tlm_q[j] & ~safe_eff;
            inv_vec[j]          = inv_q[j];
        end
    end

    //--------------------------------------------------------------------------
    // generators
    //--------------------------------------------------------------------------
    wire [N_CH-1:0] ds_out, pwm_out;
    wire            ds_frame, ds_late, ds_busy;

    nexa_dshot_tx #(.N_CH(N_CH)) u_ds (
        .clk(clk), .rst_n(rst_n), .en_i(en_q),
        .bit_per_i(dsbit_q), .t0h_i(dst0_q), .t1h_i(dst1_q), .frame_per_i(dsper_q),
        .cmd_i(cmd_vec), .tlm_i(tlm_vec), .inv_i(inv_vec),
        .out_o(ds_out), .frame_o(ds_frame), .late_o(ds_late), .busy_o(ds_busy)
    );

    nexa_pwm_gen #(.N_CH(N_CH)) u_pwm (
        .clk(clk), .rst_n(rst_n), .en_i(en_q), .safe_i(safe_eff),
        .period_i(pwmper_q), .min_i(pwmmin_q), .max_i(pwmmax_q), .safe_w_i(pwmsafe_q),
        .cmd_i(cmd_vec),
        .out_o(pwm_out)
    );

    //==========================================================================
    // registers, command intake, stale watchdog
    //==========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            en_q      <= 1'b0;
            safe_q    <= 1'b0;
            man_q     <= 1'b0;
            late_q    <= 1'b0;
            stale_q   <= 1'b1;                          // safe until the first sample
            wd_q      <= DEF_WD;
            wdcnt_q   <= 24'd0;
            dsbit_q   <= DEF_BIT;
            dst0_q    <= DEF_T0H;
            dst1_q    <= DEF_T1H;
            dsper_q   <= DEF_DSP;
            pwmper_q  <= DEF_PWMP;
            pwmmin_q  <= DEF_MIN;
            pwmmax_q  <= DEF_MAX;
            pwmsafe_q <= DEF_MIN;
            frames_q  <= 16'd0;
            for (i = 0; i < N_CH; i = i + 1) begin
                mode_q[i] <= 2'd0;
                tlm_q[i]  <= 1'b0;
                inv_q[i]  <= 1'b0;
                cmdm_q[i] <= 11'd0;
                inl_q[i]  <= 11'd0;
            end
        end else begin
            // ---- register writes ----
            if (reg_wr) begin
                case (widx)
                    10'd0: if (reg_wstrb[0]) begin
                        en_q   <= reg_wdata[0];
                        safe_q <= reg_wdata[1];
                        man_q  <= reg_wdata[2];
                    end
                    10'd1: if (reg_wstrb[0] && reg_wdata[2]) late_q <= 1'b0;
                    10'd3: wd_q      <= merge({8'd0, wd_q},      reg_wdata, reg_wstrb);
                    10'd4: dsbit_q   <= merge({16'd0, dsbit_q},  reg_wdata, reg_wstrb);
                    10'd5: dst0_q    <= merge({16'd0, dst0_q},   reg_wdata, reg_wstrb);
                    10'd6: dst1_q    <= merge({16'd0, dst1_q},   reg_wdata, reg_wstrb);
                    10'd7: dsper_q   <= merge({12'd0, dsper_q},  reg_wdata, reg_wstrb);
                    10'd8: pwmper_q  <= merge({12'd0, pwmper_q}, reg_wdata, reg_wstrb);
                    10'd9: pwmmin_q  <= merge({12'd0, pwmmin_q}, reg_wdata, reg_wstrb);
                    10'd10: pwmmax_q <= merge({12'd0, pwmmax_q}, reg_wdata, reg_wstrb);
                    10'd11: pwmsafe_q <= merge({12'd0, pwmsafe_q}, reg_wdata, reg_wstrb);
                    default: ;
                endcase
                for (i = 0; i < N_CH; i = i + 1) begin
                    if (widx == (10'd16 + i)) begin
                        if (reg_wstrb[0]) mode_q[i] <= reg_wdata[1:0];
                        if (reg_wstrb[1]) begin tlm_q[i] <= reg_wdata[8]; inv_q[i] <= reg_wdata[9]; end
                    end
                    if (widx == (10'd32 + i)) cmdm_q[i] <= merge({21'd0, cmdm_q[i]}, reg_wdata, reg_wstrb);
                end
            end

            // ---- command stream ----
            if (in_valid_i) begin
                for (i = 0; i < N_CH; i = i + 1)
                    inl_q[i] <= (in_data_i[i*16 +: 16] > 16'd2047) ? 11'd2047 : in_data_i[i*16 +: 11];
            end

            // ---- stale watchdog ----
            if (in_valid_i) begin
                wdcnt_q <= 24'd0;
                stale_q <= 1'b0;
            end else if (wd_q != 24'd0 && !stale_q) begin
                if (wdcnt_q >= wd_q) stale_q <= 1'b1;
                else                 wdcnt_q <= wdcnt_q + 24'd1;
            end

            // ---- counters / flags ----
            if (ds_frame) frames_q <= frames_q + 16'd1;
            if (ds_late)  late_q   <= 1'b1;
        end
    end

    // ---- pins (registered) ----
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) pin_o <= {N_CH{1'b0}};
        else begin
            for (i_pin = 0; i_pin < N_CH; i_pin = i_pin + 1)
                pin_o[i_pin] <= (mode_q[i_pin] == 2'd2) ? ds_out[i_pin] :
                                (mode_q[i_pin] == 2'd1) ? pwm_out[i_pin] : 1'b0;
        end
    end

    //==========================================================================
    // register read
    //==========================================================================
    reg hit;
    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;
        hit       = 1'b0;
        case (widx)
            10'd0:  begin reg_rdata = {29'd0, man_q, safe_q, en_q};                      hit = 1'b1; end
            10'd1:  begin reg_rdata = {28'd0, ds_busy, late_q, stale_eff, safe_eff};     hit = 1'b1; end
            10'd2:  begin reg_rdata = {16'd0, frames_q};   hit = 1'b1; reg_err = reg_pwrite; end
            10'd3:  begin reg_rdata = {8'd0, wd_q};        hit = 1'b1; end
            10'd4:  begin reg_rdata = {16'd0, dsbit_q};    hit = 1'b1; end
            10'd5:  begin reg_rdata = {16'd0, dst0_q};     hit = 1'b1; end
            10'd6:  begin reg_rdata = {16'd0, dst1_q};     hit = 1'b1; end
            10'd7:  begin reg_rdata = {12'd0, dsper_q};    hit = 1'b1; end
            10'd8:  begin reg_rdata = {12'd0, pwmper_q};   hit = 1'b1; end
            10'd9:  begin reg_rdata = {12'd0, pwmmin_q};   hit = 1'b1; end
            10'd10: begin reg_rdata = {12'd0, pwmmax_q};   hit = 1'b1; end
            10'd11: begin reg_rdata = {12'd0, pwmsafe_q};  hit = 1'b1; end
            10'd12: begin reg_rdata = {16'd0, INFO_N, VERSION}; hit = 1'b1; reg_err = reg_pwrite; end
            default: ;
        endcase
        for (j_rd = 0; j_rd < N_CH; j_rd = j_rd + 1) begin
            if (widx == (10'd16 + j_rd)) begin reg_rdata = {22'd0, inv_q[j_rd], tlm_q[j_rd], 6'd0, mode_q[j_rd]}; hit = 1'b1; end
            if (widx == (10'd32 + j_rd)) begin reg_rdata = {21'd0, cmdm_q[j_rd]};                               hit = 1'b1; end
            if (widx == (10'd48 + j_rd)) begin reg_rdata = {21'd0, cmd_vec[j_rd*11 +: 11]};                     hit = 1'b1; reg_err = reg_pwrite; end
        end
        if (!hit) reg_err = 1'b1;
    end

endmodule