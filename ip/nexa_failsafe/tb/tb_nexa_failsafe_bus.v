//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_failsafe_bus.v
//  Module      : tb_nexa_failsafe_bus
//  Description : Integration check. Puts nexa_apb_failsafe in APB slot
//                NEXA_APB_FAILSAFE (19) next to the real nexa_apb_timer (slot 1)
//                behind the real nexa_apb_mux, with the SoC bus signal widths
//                (32-bit paddr, one-hot 32-bit psel, paddr[11:0] to the slave).
//                No project file is modified: SLOT_EN is overridden by parameter
//                here only. Prints "TB RESULT: PASS" or "TB RESULT: FAIL".
//  Tests       : 1 both slaves answer at their own slot (CAP registers)
//                2 write/readback on both slots, no cross-talk
//                3 unpopulated slot answers PREADY, PRDATA = 0
//                4 PSLVERR from the failsafe reaches the master, timer unaffected
//                5 arm / disarm through the bus, motor_en_o follows
//------------------------------------------------------------------------------
`timescale 1ns/1ps
`include "nexa_addr_map.vh"

module tb_nexa_failsafe_bus;

    localparam NUM_SLOTS = `NEXA_APB_NUM_SLOTS;
    localparam [NUM_SLOTS-1:0] SLOT_EN = (32'd1 << `NEXA_APB_TIMER) |
                                         (32'd1 << `NEXA_APB_FAILSAFE);

    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    //--------------------------------------------------------------------------
    // APB master (same phases as nexa_axi2apb_bridge)
    //--------------------------------------------------------------------------
    reg         m_sel = 1'b0, penable = 1'b0, pwrite = 1'b0;
    reg  [31:0] paddr  = 32'd0;
    reg  [31:0] pwdata = 32'd0;
    reg  [3:0]  pstrb  = 4'hF;

    wire [NUM_SLOTS-1:0] psel = m_sel ? (32'd1 << paddr[16:12]) : 32'd0;

    wire [NUM_SLOTS-1:0]    pready_v, pslverr_v;
    wire [NUM_SLOTS*32-1:0] prdata_v;
    wire        pready, pslverr;
    wire [31:0] prdata;

    //--------------------------------------------------------------------------
    // Slaves
    //--------------------------------------------------------------------------
    wire [31:0] timer_prdata, fs_prdata;
    wire        timer_pready, timer_pslverr, fs_pready, fs_pslverr;

    nexa_apb_timer #(.NUM_CH(4), .WIDTH(32), .PSC_W(32)) u_timer (
        .clk(clk), .rst_n(rst_n),
        .psel(psel[`NEXA_APB_TIMER]), .penable(penable), .pwrite(pwrite),
        .paddr(paddr[11:0]), .pwdata(pwdata), .pstrb(pstrb),
        .prdata(timer_prdata), .pready(timer_pready), .pslverr(timer_pslverr),
        .irq_o(), .ch_irq_o(), .tc_o()
    );

    wire armed_o, motor_en_o, fs_active_o, fs_kill_o, wdt_rst_o, fs_irq_o;
    wire [1:0] fs_action_o, arm_state_o;

    nexa_apb_failsafe u_fs (                       // default parameters
        .clk(clk), .rst_n(rst_n), .por_n(rst_n),   // single-reset system
        .psel(psel[`NEXA_APB_FAILSAFE]), .penable(penable), .pwrite(pwrite),
        .paddr(paddr[11:0]), .pwdata(pwdata), .pstrb(pstrb),
        .prdata(fs_prdata), .pready(fs_pready), .pslverr(fs_pslverr),
        .tick_i(1'b0), .tick_o(),
        .alive_i(3'b000), .flt_i(4'b0000), .prearm_i(4'b1111),
        .rc_arm_i(1'b0), .thr_low_i(1'b1),
        .wdt_halt_i(1'b0), .wdt_kick_i(1'b0),
        .armed_o(armed_o), .motor_en_o(motor_en_o), .arm_state_o(arm_state_o),
        .fs_action_o(fs_action_o), .fs_active_o(fs_active_o), .fs_kill_o(fs_kill_o),
        .wdt_rst_req_o(wdt_rst_o), .irq_o(fs_irq_o)
    );

    // response vectors built exactly like nexa_soc_min builds bus_prdata
    assign pready_v  = ({NUM_SLOTS{timer_pready}}  & (32'd1 << `NEXA_APB_TIMER))
                     | ({NUM_SLOTS{fs_pready}}     & (32'd1 << `NEXA_APB_FAILSAFE));
    assign pslverr_v = ({NUM_SLOTS{timer_pslverr}} & (32'd1 << `NEXA_APB_TIMER))
                     | ({NUM_SLOTS{fs_pslverr}}    & (32'd1 << `NEXA_APB_FAILSAFE));
    assign prdata_v  = ({{(NUM_SLOTS*32-32){1'b0}}, timer_prdata} << (`NEXA_APB_TIMER*32))
                     | ({{(NUM_SLOTS*32-32){1'b0}}, fs_prdata}    << (`NEXA_APB_FAILSAFE*32));

    nexa_apb_mux #(.NUM_SLOTS(NUM_SLOTS), .DATA_W(32), .SLOT_EN(SLOT_EN)) u_mux (
        .psel(psel), .pready_i(pready_v), .pslverr_i(pslverr_v), .prdata_i(prdata_v),
        .pready_o(pready), .pslverr_o(pslverr), .prdata_o(prdata)
    );

    //--------------------------------------------------------------------------
    // Bookkeeping and bus tasks
    //--------------------------------------------------------------------------
    integer    err_cnt = 0;
    integer    chk_cnt = 0;
    reg [31:0] rd;
    reg        err, rdy;

    task check(input [639:0] name, input [31:0] got, input [31:0] exp);
        begin
            chk_cnt = chk_cnt + 1;
            if (got !== exp) begin
                err_cnt = err_cnt + 1;
                $display("[%0t] FAIL %0s : got 0x%08h, expected 0x%08h", $time, name, got, exp);
            end
        end
    endtask

    function [31:0] slot_addr;
        input [4:0]  slot;
        input [11:0] off;
        begin
            slot_addr = `NEXA_APB_BASE | ({27'd0, slot} << `NEXA_APB_SLOT_W) | {20'd0, off};
        end
    endfunction

    task bus_write(input [31:0] a, input [31:0] d);
        begin
            @(posedge clk); #1;
            m_sel = 1'b1; penable = 1'b0; pwrite = 1'b1; paddr = a; pwdata = d; pstrb = 4'hF;
            @(posedge clk); #1;
            penable = 1'b1;
            @(negedge clk);
            err = pslverr; rdy = pready;
            @(posedge clk); #1;
            m_sel = 1'b0; penable = 1'b0; pwrite = 1'b0;
        end
    endtask

    task bus_read(input [31:0] a);
        begin
            @(posedge clk); #1;
            m_sel = 1'b1; penable = 1'b0; pwrite = 1'b0; paddr = a; pstrb = 4'hF;
            @(posedge clk); #1;
            penable = 1'b1;
            @(negedge clk);
            rd = prdata; err = pslverr; rdy = pready;
            @(posedge clk); #1;
            m_sel = 1'b0; penable = 1'b0;
        end
    endtask

    task wait_clk(input integer n);
        begin repeat (n) @(posedge clk); end
    endtask

    localparam [4:0] S_TMR = `NEXA_APB_TIMER, S_FS = `NEXA_APB_FAILSAFE, S_NONE = 5'd10;

    initial begin
        #5_000_000;
        $display("TB RESULT: FAIL (global timeout)");
        $finish;
    end

    initial begin
        rst_n = 1'b0;
        repeat (5) @(posedge clk);
        #1 rst_n = 1'b1;
        wait_clk(3);

        $display("[TEST 1] each slave answers at its own slot");
        bus_read(slot_addr(S_FS,  12'hF00));  check("FS CAP",     rd, 32'h4653_0403);  check("FS rdy",  rdy, 1);
        bus_read(slot_addr(S_TMR, 12'hF04));  check("TIMER CAP",  rd, 32'h544D_2004);
        bus_read(slot_addr(S_TMR, 12'hF08));  check("TIMER CAP2", rd, 32'h0000_0020);
        bus_read(slot_addr(S_FS,  12'hF08));  check("FS VERSION", rd, 32'h0001_0200);

        $display("[TEST 2] write/readback, no cross-talk");
        bus_write(slot_addr(S_TMR, 12'h008), 32'h0000_0055);       // timer ch0 PRESCALER
        bus_write(slot_addr(S_FS,  12'h014), 32'h0000_0005);       // failsafe PRE_MASK
        bus_read(slot_addr(S_TMR, 12'h008));  check("timer PSC",   rd, 32'h55);
        bus_read(slot_addr(S_FS,  12'h014));  check("FS PRE_MASK", rd, 32'h5);
        bus_write(slot_addr(S_FS,  12'h014), 32'h0000_000F);
        bus_read(slot_addr(S_TMR, 12'h008));  check("timer PSC untouched", rd, 32'h55);

        $display("[TEST 3] unpopulated slot");
        bus_read(slot_addr(S_NONE, 12'h000)); check("empty PRDATA", rd, 0);
        check("empty PREADY", rdy, 1);
        check("empty no PSLVERR", err, 0);

        $display("[TEST 4] PSLVERR from failsafe, timer unaffected");
        bus_write(slot_addr(S_FS, 12'h008), 32'h0);                 // STATUS is read-only
        check("FS PSLVERR", err, 1);
        bus_write(slot_addr(S_TMR, 12'h008), 32'h0000_0066);
        check("timer no PSLVERR", err, 0);
        bus_read(slot_addr(S_TMR, 12'h008));  check("timer PSC", rd, 32'h66);

        $display("[TEST 5] arm / disarm through the bus");
        check("armed reset", armed_o, 0);
        check("motor_en reset", motor_en_o, 0);
        bus_write(slot_addr(S_FS, 12'h00C), 32'hA5A5_0001);
        wait_clk(4);
        check("armed", armed_o, 1);
        check("motor_en", motor_en_o, 1);
        bus_read(slot_addr(S_FS, 12'h008));  check("STATUS", rd & 32'hF, 32'hD);
        bus_write(slot_addr(S_FS, 12'h00C), 32'hA5A5_0000);
        wait_clk(4);
        check("disarmed", armed_o, 0);
        check("motor_en off", motor_en_o, 0);

        wait_clk(5);
        $display("");
        $display("======================================");
        if (err_cnt == 0) $display("  TB RESULT: PASS (%0d checks)", chk_cnt);
        else              $display("  TB RESULT: FAIL (%0d errors / %0d checks)", err_cnt, chk_cnt);
        $display("======================================");
        $finish;
    end

endmodule
