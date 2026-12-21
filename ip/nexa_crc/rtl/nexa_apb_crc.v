//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_apb_crc.v
//  Module      : nexa_apb_crc
//  Description : APB CRC peripheral (APB slot NEXA_APB_CRC, 0x4001_4000).
//                Programmable CRC of width 8 / 16 / 24 / 32 with the usual
//                catalogue parameters (polynomial, initial value, input and
//                output reflection, final XOR). Software feeds bytes, half-words
//                or words; commands go through a small queue so INIT and DATA
//                keep their order and a burst of writes does not stall the bus.
//  Clock/Reset : clk / rst_n (async assert, active-low); one clock domain.
//  Version     : 1.0
//  Parameters  : FIFO_AW  command queue depth = 2^FIFO_AW (1..6), default 1 (2 entries)
//                UNROLL   message bits per clock: 1, 2, 4 or 8, default 4
//                (small defaults on purpose: the queue is the largest part of the
//                 block; one APB store takes longer than the engine needs for a
//                 word at UNROLL = 4. Raise them only for bursty / DMA writers.)
//
//  Register map (offset from slot base)
//    0x000 CFG     RW  [1:0] WSEL (width = 8*(WSEL+1))  [2] REFIN  [3] REFOUT
//                      reset 0xF = 32 bit, reflected in and out
//    0x004 POLY    RW  polynomial, normal (non-reflected) form, right-aligned
//                      reset 0x04C11DB7
//    0x008 INIT    RW  initial value, right-aligned           reset 0xFFFFFFFF
//    0x00C XOROUT  RW  final XOR, right-aligned               reset 0xFFFFFFFF
//    0x010 DATA    W   feed data; PSTRB gives the size: 0001 = 1 byte, 0011 = 2,
//                      0111 = 3, 1111 = 4; byte 0 (bits 7:0) is processed first
//                  R   same as RESULT
//    0x014 RESULT  RO  CRC after output reflection / XOR / width mask
//    0x018 CTRL    W   [0] INIT: queue "load the initial value" (reads 0)
//    0x01C STATUS  RO  [0] BUSY  [1] QUEUE_EMPTY  [2] QUEUE_FULL
//                  W1C [8] OVR (write while the queue was full, dropped)
//                      [9] CFGERR (config write while busy, ignored)
//                      [10] BADSTRB (DATA write with an unsupported PSTRB, ignored)
//    0x020 FSTAT   RO  [FIFO_AW:0] queued commands
//    0xF00 ID      RO  [31:16] = 0x4352 'CR', [15:8] = 32 (max width), [7:0] = 1
//    0xF04 CAP     RO  [7:0] FIFO_AW, [15:8] UNROLL
//
//  Typical use : CFG/POLY/INIT/XOROUT once, then per message:
//                  CTRL = 1 (INIT);  DATA = ... (any mix of sizes);
//                  wait STATUS.BUSY = 0;  read RESULT
//
//  Notes       : - CFG, POLY, INIT, XOROUT are locked while BUSY = 1: such a write
//                  is ignored and sets CFGERR.
//                - RESULT is valid when BUSY = 0 (it shows the running value
//                  while data is still being processed).
//                - Unmapped / unaligned address and writes to RO registers
//                  -> PSLVERR. No wait states.
//                - reg_rdata / reg_err are pure functions of the address (regif
//                  samples them in the APB setup phase).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_apb_crc #(
    parameter FIFO_AW = 1,
    parameter UNROLL  = 4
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
    output wire            pslverr
);

    //==========================================================================
    // Constants
    //==========================================================================
    localparam [11:0] A_CFG    = 12'h000,
                      A_POLY   = 12'h004,
                      A_INIT   = 12'h008,
                      A_XOR    = 12'h00C,
                      A_DATA   = 12'h010,
                      A_RES    = 12'h014,
                      A_CTRL   = 12'h018,
                      A_STATUS = 12'h01C,
                      A_FSTAT  = 12'h020,
                      A_ID     = 12'hF00,
                      A_CAP    = 12'hF04;

    localparam [7:0] CAP_FAW = FIFO_AW[7:0];
    localparam [7:0] CAP_UNR = UNROLL[7:0];
    localparam [FIFO_AW:0] FIFO_DEPTH = {1'b1, {FIFO_AW{1'b0}}};

    localparam CMD_W = 35;              // {init, nbytes-1[1:0], data[31:0]}

    //==========================================================================
    // Register interface
    //==========================================================================
    wire        reg_wr, reg_pwrite;
    // this block has no read side effects, so the read strobe is not used
    // verilator lint_off UNUSEDSIGNAL
    wire        reg_rd;
    // verilator lint_on UNUSEDSIGNAL
    wire [11:0] reg_addr;
    wire [31:0] reg_wdata;
    wire [3:0]  reg_wstrb;
    reg  [31:0] reg_rdata;
    reg         reg_err;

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
    // State
    //==========================================================================
    reg  [1:0]  wsel_q;
    reg         refin_q, refout_q;
    reg  [31:0] poly_q, init_q, xor_q;
    reg         ovr_q, cfgerr_q, badstrb_q;

    wire                 fifo_vld;
    wire [CMD_W-1:0]     fifo_head;
    wire [FIFO_AW:0]     fifo_cnt;
    wire                 eng_pop, eng_busy;
    wire [31:0]          crc_j, poly_j, init_j, res_w;

    wire fifo_full = fifo_cnt[FIFO_AW];
    wire busy_w    = fifo_vld | eng_busy;

    //==========================================================================
    // Address decode
    //==========================================================================
    wire wr_cfg    = reg_wr && (reg_addr == A_CFG);
    wire wr_poly   = reg_wr && (reg_addr == A_POLY);
    wire wr_init   = reg_wr && (reg_addr == A_INIT);
    wire wr_xor    = reg_wr && (reg_addr == A_XOR);
    wire wr_data   = reg_wr && (reg_addr == A_DATA);
    wire wr_ctrl   = reg_wr && (reg_addr == A_CTRL);
    wire wr_status = reg_wr && (reg_addr == A_STATUS);

    //==========================================================================
    // Register images and byte-lane merges
    //==========================================================================
    reg [31:0] cfg_r, status_r;

    always @* begin
        cfg_r = 32'd0;
        cfg_r[1:0] = wsel_q;
        cfg_r[2]   = refin_q;
        cfg_r[3]   = refout_q;

        status_r = 32'd0;
        status_r[0]  = busy_w;
        status_r[1]  = ~fifo_vld;
        status_r[2]  = fifo_full;
        status_r[8]  = ovr_q;
        status_r[9]  = cfgerr_q;
        status_r[10] = badstrb_q;
    end

    // only the low bits of the merged CFG value are used (the register width);
    // the unused upper bits are intentional
    // verilator lint_off UNUSEDSIGNAL
    wire [31:0] w_cfg  = mrg(cfg_r,  reg_wdata, sm);
    // verilator lint_on UNUSEDSIGNAL
    wire [31:0] w_poly = mrg(poly_q, reg_wdata, sm);
    wire [31:0] w_init = mrg(init_q, reg_wdata, sm);
    wire [31:0] w_xor  = mrg(xor_q,  reg_wdata, sm);

    //==========================================================================
    // Configuration (locked while busy)
    //==========================================================================
    wire cfg_wr_any = wr_cfg | wr_poly | wr_init | wr_xor;
    wire cfg_ok     = ~busy_w;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wsel_q   <= 2'd3;
            refin_q  <= 1'b1;
            refout_q <= 1'b1;
            poly_q   <= 32'h04C1_1DB7;
            init_q   <= 32'hFFFF_FFFF;
            xor_q    <= 32'hFFFF_FFFF;
        end else if (cfg_ok) begin
            if (wr_cfg) begin
                wsel_q   <= w_cfg[1:0];
                refin_q  <= w_cfg[2];
                refout_q <= w_cfg[3];
            end
            if (wr_poly) poly_q <= w_poly;
            if (wr_init) init_q <= w_init;
            if (wr_xor)  xor_q  <= w_xor;
        end
    end

    //==========================================================================
    // Command queue: DATA (size from PSTRB) and INIT, in program order
    //==========================================================================
    // PSTRB -> {valid, size-1}. Written as a function in continuous assignments
    // on purpose: an "always @*" block only runs when reg_wstrb CHANGES, so if
    // PSTRB is constant from time zero (e.g. 4'hF) strb_ok / nm1 stay at X in
    // simulation and the first full-word writes are silently dropped.
    function [2:0] strb_dec;
        input [3:0] st;
        begin
            case (st)
                4'b0001: strb_dec = {1'b1, 2'd0};
                4'b0011: strb_dec = {1'b1, 2'd1};
                4'b0111: strb_dec = {1'b1, 2'd2};
                4'b1111: strb_dec = {1'b1, 2'd3};
                default: strb_dec = {1'b0, 2'd0};
            endcase
        end
    endfunction

    wire [2:0] strb_d  = strb_dec(reg_wstrb);
    wire       strb_ok = strb_d[2];
    wire [1:0] nm1     = strb_d[1:0];

    wire req_init = wr_ctrl && reg_wstrb[0] && reg_wdata[0];
    wire req_data = wr_data && strb_ok;
    wire req      = req_init | req_data;
    wire push     = req & ~fifo_full;

    wire [CMD_W-1:0] push_word = req_init ? {1'b1, 2'b00, 32'd0}
                                          : {1'b0, nm1, reg_wdata};

    nexa_sync_fifo #(.DATA_W(CMD_W), .ADDR_W(FIFO_AW)) u_fifo (
        .clk(clk), .rst_n(rst_n),
        .wr_en_i(push), .wr_data_i(push_word),
        .rd_ready_i(eng_pop), .rd_valid_o(fifo_vld),
        .rd_data_o(fifo_head), .count_o(fifo_cnt)
    );

    //==========================================================================
    // Engine and width alignment
    //==========================================================================
    nexa_crc_eng #(.UNROLL(UNROLL)) u_eng (
        .clk(clk), .rst_n(rst_n),
        .poly_j_i(poly_j), .init_j_i(init_j), .refin_i(refin_q),
        .cmd_vld_i(fifo_vld),
        .cmd_init_i(fifo_head[34]),
        .cmd_nm1_i(fifo_head[33:32]),
        .cmd_data_i(fifo_head[31:0]),
        .cmd_pop_o(eng_pop),
        .busy_o(eng_busy),
        .crc_o(crc_j)
    );

    nexa_crc_align u_align (
        .wsel_i(wsel_q), .refout_i(refout_q),
        .poly_i(poly_q), .init_i(init_q), .xorout_i(xor_q), .crc_i(crc_j),
        .poly_j_o(poly_j), .init_j_o(init_j), .res_o(res_w)
    );

    //==========================================================================
    // Sticky status flags (write 1 to clear; a new event in the same cycle wins)
    //==========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ovr_q     <= 1'b0;
            cfgerr_q  <= 1'b0;
            badstrb_q <= 1'b0;
        end else begin
            if (wr_status && reg_wstrb[1]) begin
                if (reg_wdata[8])  ovr_q     <= 1'b0;
                if (reg_wdata[9])  cfgerr_q  <= 1'b0;
                if (reg_wdata[10]) badstrb_q <= 1'b0;
            end
            if (req & fifo_full)           ovr_q     <= 1'b1;
            if (cfg_wr_any & busy_w)       cfgerr_q  <= 1'b1;
            if (wr_data & ~strb_ok)        badstrb_q <= 1'b1;
        end
    end

    //==========================================================================
    // Read mux: pure function of reg_addr / reg_pwrite
    //==========================================================================
    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;
        case (reg_addr)
            A_CFG:    reg_rdata = cfg_r;
            A_POLY:   reg_rdata = poly_q;
            A_INIT:   reg_rdata = init_q;
            A_XOR:    reg_rdata = xor_q;
            A_DATA:   reg_rdata = res_w;
            A_RES: begin
                reg_rdata = res_w;
                reg_err   = reg_pwrite;
            end
            A_CTRL:   reg_rdata = 32'd0;
            A_STATUS: reg_rdata = status_r;
            A_FSTAT: begin
                reg_rdata[FIFO_AW:0] = fifo_cnt;
                reg_err              = reg_pwrite;
            end
            A_ID: begin
                reg_rdata[31:16] = 16'h4352;           // 'CR'
                reg_rdata[15:8]  = 8'd32;
                reg_rdata[7:0]   = 8'd1;
                reg_err          = reg_pwrite;
            end
            A_CAP: begin
                reg_rdata[7:0]   = CAP_FAW;
                reg_rdata[15:8]  = CAP_UNR;
                reg_err          = reg_pwrite;
            end
            default:  reg_err = 1'b1;
        endcase
    end

    //==========================================================================
    // Simulation-only protocol checks (ignored by synthesis)
    //==========================================================================
`ifndef SYNTHESIS
    integer     chk_err;
    reg         chk_rdy_q, busy_d_q;
    reg [1:0]   wsel_d_q;
    reg [31:0]  poly_d_q;
    initial chk_err = 0;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) chk_rdy_q <= 1'b0;
        else        chk_rdy_q <= 1'b1;
    end

    always @(posedge clk) begin
        busy_d_q <= busy_w;
        wsel_d_q <= wsel_q;
        poly_d_q <= poly_q;
        if (chk_rdy_q) begin
            if (fifo_cnt > FIFO_DEPTH) begin
                chk_err <= chk_err + 1;
                $display("[%0t] nexa_apb_crc ASSERT: queue count beyond its depth", $time);
            end
            // the config lock must hold: nothing may change while busy
            if (busy_d_q && ((wsel_q !== wsel_d_q) || (poly_q !== poly_d_q))) begin
                chk_err <= chk_err + 1;
                $display("[%0t] nexa_apb_crc ASSERT: CFG/POLY changed while busy", $time);
            end
        end
    end

    initial begin
        if (FIFO_AW < 1 || FIFO_AW > 6)
            $display("nexa_apb_crc: ERROR FIFO_AW must be 1..6");
        if (UNROLL != 1 && UNROLL != 2 && UNROLL != 4 && UNROLL != 8)
            $display("nexa_apb_crc: ERROR UNROLL must be 1, 2, 4 or 8");
    end
`endif

endmodule