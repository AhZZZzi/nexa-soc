//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_soc_min.v
//  Module      : tb_nexa_soc_min
//  Description : Self-checking testbench. Runs one firmware image (FW_HEX) on
//                the CPU and waits for the result code in SRAM word 0. A DVP
//                pattern generator drives the camera pins (16 x 12 frame).
//  Clock/Reset : 100 MHz clock, active-low external reset
//  Version     : 1.2
//  Notes       : Run from the nexa/ root so FW_HEX resolves.
//                Each firmware has its own image: soc/fw/<name>.hex.
//                Select it on the vsim line, for example:
//                  test_bus : -gFW_HEX=soc/fw/test_bus.hex -gEXPECTED_BUS_ERR=4
//                  test_cam : -gFW_HEX=soc/fw/test_cam.hex -gEXPECTED_BUS_ERR=0
//                  test_cam1 : -gFW_HEX=soc/fw/build/test_cam1.hex -gEXPECTED_BUS_ERR=0
//                PASS code 0x600D600D, FAIL code 0xDEAD00xx.
//                Also checks the number of bus_err_o pulses.
//------------------------------------------------------------------------------
`timescale 1ns/1ps
`include "nexa_addr_map.vh"

module tb_nexa_soc_min;

    parameter FW_HEX           = "soc/fw/build/test_bus.hex";
    parameter TIMEOUT_CYCLES   = 200000;
    parameter EXPECTED_BUS_ERR = 4;
    parameter TRACE            = 0;

    reg clk = 1'b0;
    reg rst_ext_n = 1'b0;
    always #5 clk = ~clk;

    localparam NUM_SLOTS = `NEXA_APB_NUM_SLOTS;

    wire        trap, bus_err;
    wire [9:0]  dbg_led;
    wire [31:0] dbg_hex;

    // ---------------- debug I/O on APB slot 4 (stand-in for the board) ----------------
    wire                 soc_rst_n;
    wire [31:0]          apb_paddr, apb_pwdata;
    wire [NUM_SLOTS-1:0] apb_psel;
    wire                 apb_penable, apb_pwrite;
    wire [3:0]           apb_pstrb;
    wire [31:0]          dbg_prdata;
    wire                 dbg_pready, dbg_pslverr;

    nexa_apb_dbgio u_dbgio (
        .clk(clk), .rst_n(soc_rst_n),
        .psel(apb_psel[`NEXA_APB_GPIO]), .penable(apb_penable), .pwrite(apb_pwrite),
        .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
        .prdata(dbg_prdata), .pready(dbg_pready), .pslverr(dbg_pslverr),
        .sw_i(10'd0), .led_o(dbg_led), .hex_o(dbg_hex)
    );

    wire [NUM_SLOTS-1:0]    ext_pready  = {NUM_SLOTS{1'b1}};
    wire [NUM_SLOTS-1:0]    ext_pslverr = {{(NUM_SLOTS-1){1'b0}}, dbg_pslverr} << `NEXA_APB_GPIO;
    wire [NUM_SLOTS*32-1:0] ext_prdata  = {{(NUM_SLOTS*32-32){1'b0}}, dbg_prdata} << (`NEXA_APB_GPIO*32);

    // ---------------- camera stand-ins: DVP pattern generators ----------------
    // camera 0: 16 x 12 (192 pixels), keep in sync with test_cam.c and de10_top.v
    // camera 1:  8 x  6 ( 48 pixels), keep in sync with test_cam1.c and de10_top.v
    reg pclk0 = 1'b0;
    always #20 pclk0 = ~pclk0;                   // 25 MHz, asynchronous to clk
    reg pclk1 = 1'b0;
    always #40 pclk1 = ~pclk1;                   // 12.5 MHz, asynchronous to both

    wire       cam0_vsync, cam0_href;
    wire [7:0] cam0_data;
    wire       cam1_vsync, cam1_href;
    wire [7:0] cam1_data;

    nexa_dvp_gen #(.WIDTH(16), .HEIGHT(12), .H_GAP(16), .V_BLANK(4)) u_cam0_gen (
        .pclk(pclk0), .rst_n(rst_ext_n), .en_i(1'b1),
        .vsync_o(cam0_vsync), .href_o(cam0_href), .data_o(cam0_data)
    );

    nexa_dvp_gen #(.WIDTH(8), .HEIGHT(6), .H_GAP(16), .V_BLANK(4)) u_cam1_gen (
        .pclk(pclk1), .rst_n(rst_ext_n), .en_i(1'b1),
        .vsync_o(cam1_vsync), .href_o(cam1_href), .data_o(cam1_data)
    );

    nexa_soc_min #(.ROM_INIT_FILE(FW_HEX), .CAM0_EXP_PIX(192), .CAM1_EXP_PIX(48)) dut (
        .clk        (clk),
        .rst_ext_n  (rst_ext_n),
        .boot_mode_i(2'b00),
        .ext_irq_i  (6'd0),
        .trap_o     (trap),
        .bus_err_o  (bus_err),
        .rst_n_o    (soc_rst_n),
        .apb_paddr_o  (apb_paddr),   .apb_psel_o   (apb_psel),
        .apb_penable_o(apb_penable), .apb_pwrite_o (apb_pwrite),
        .apb_pwdata_o (apb_pwdata),  .apb_pstrb_o  (apb_pstrb),
        .apb_pready_i (ext_pready),  .apb_pslverr_i(ext_pslverr),
        .apb_prdata_i (ext_prdata),
        .cam0_pclk_i (pclk0),
        .cam0_vsync_i(cam0_vsync),
        .cam0_href_i (cam0_href),
        .cam0_data_i (cam0_data),
        .cam1_pclk_i (pclk1),
        .cam1_vsync_i(cam1_vsync),
        .cam1_href_i (cam1_href),
        .cam1_data_i (cam1_data)
    );

    // ---------------- bus error counter ----------------
    integer err_cnt = 0;
    always @(posedge clk) if (bus_err) err_cnt <= err_cnt + 1;

    // ---------------- result probe (SRAM word 0) ----------------
    reg [31:0] result;
    // SRAM word 0 = one byte of each of the four lanes (nexa_mem_1rw g_ram)
    always @(posedge clk) result <= {dut.u_bus.u_sram.u_mem.g_ram.g_lane[3].lane[0],
                                     dut.u_bus.u_sram.u_mem.g_ram.g_lane[2].lane[0],
                                     dut.u_bus.u_sram.u_mem.g_ram.g_lane[1].lane[0],
                                     dut.u_bus.u_sram.u_mem.g_ram.g_lane[0].lane[0]};

    // ---------------- optional CPU access trace ----------------
    always @(posedge clk) if (TRACE) begin
        if (dut.cpu_awvalid && dut.cpu_awready)
            $display("[%0t] CPU AW  %08x", $time, dut.cpu_awaddr);
        if (dut.cpu_wvalid && dut.cpu_wready)
            $display("[%0t] CPU W   %08x strb=%b", $time, dut.cpu_wdata, dut.cpu_wstrb);
        if (dut.cpu_arvalid && dut.cpu_arready)
            $display("[%0t] CPU AR  %08x", $time, dut.cpu_araddr);
        if (dut.cpu_rvalid && dut.cpu_rready)
            $display("[%0t] CPU R   %08x", $time, dut.cpu_rdata);
    end

    // ---------------- sequence ----------------
    integer cyc;
    initial begin
        result = 32'd0;
        repeat (10) @(posedge clk);
        rst_ext_n = 1'b1;

        cyc = 0;
        while (cyc < TIMEOUT_CYCLES &&
               result !== 32'h600D600D &&
               result[31:16] !== 16'hDEAD &&
               !trap) begin
            @(posedge clk);
            cyc = cyc + 1;
        end
        repeat (300) @(posedge clk);   // let the last APB writes (LED/HEX) land

        if (trap) begin
            $display("FAIL: CPU trap at cycle %0d", cyc);
        end else if (cyc >= TIMEOUT_CYCLES) begin
            $display("FAIL: timeout, result=%08x", result);
        end else if (result[31:16] === 16'hDEAD) begin
            $display("FAIL: firmware reported test #%0d (code %08x)", result[15:0], result);
        end else if (err_cnt != EXPECTED_BUS_ERR) begin
            $display("FAIL: bus_err pulses = %0d, expected %0d", err_cnt, EXPECTED_BUS_ERR);
        end else begin
            $display("PASS: firmware OK in %0d cycles, bus_err pulses = %0d, HEX=%08x LED=%03x",
                     cyc, err_cnt, dbg_hex, dbg_led);
        end
        $finish;
    end

endmodule
