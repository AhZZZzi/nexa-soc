//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : de10_top.v
//  Module      : de10_top
//  Description : DE10-Standard top: CPU + DMA + camera interface + bus +
//                bridge + SRAM, results on LEDs and 7-segment displays.
//                A DVP pattern generator on a 25 MHz pixel clock stands in for
//                the camera until a real sensor is wired to the GPIO header.
//  Clock/Reset : CLOCK_50 (50 MHz), KEY[0] = reset (press = reset)
//  Version     : 1.1
//  Notes       : LEDR[9] heartbeat (hardware)    LEDR[8] CPU trap
//                LEDR[7] bus error seen (sticky, KEY[1] clears; test_bus
//                        provokes 4 errors on purpose, so it ends up ON;
//                        test_cam must leave it OFF)
//                LEDR[6:0] test progress from firmware
//                HEX5..HEX0 = HEX_OUT[23:0]  (PASS -> 0D600D)
//                SW[1:0] -> boot mode status register.
//                FW_HEX selects the firmware image (copy the .hex next to the
//                .qpf): "test_bus.hex", "test_cam.hex" or "test_cam1.hex".
//                Camera 0 (front) stand-in: 16 x 12 = 192 pixels, pixel clock
//                CLOCK_50 / 2, must match test_cam.c and CAM0_EXP_PIX.
//                Camera 1 (down) stand-in: 8 x 6 = 48 pixels, pixel clock
//                CLOCK_50 / 4, must match test_cam1.c and CAM1_EXP_PIX.
//                pclk0_q / pclk1 are divided register clocks (test only). With
//                real cameras, drive cam0_pclk_i / cam1_pclk_i from the PCLK pins.
//------------------------------------------------------------------------------
`timescale 1ns/1ps
`include "nexa_addr_map.vh"

module de10_top (
    input  wire        CLOCK_50,
    input  wire [3:0]  KEY,
    input  wire [9:0]  SW,
    output wire [9:0]  LEDR,
    output wire [6:0]  HEX0,
    output wire [6:0]  HEX1,
    output wire [6:0]  HEX2,
    output wire [6:0]  HEX3,
    output wire [6:0]  HEX4,
    output wire [6:0]  HEX5
);

    localparam FW_HEX   = "../../../soc/fw/build/test_isp.hex";
    localparam GEN_W    = 16;
    localparam GEN_H    = 12;
    localparam GEN_PIX  = GEN_W * GEN_H;
    localparam GEN1_W   = 8;
    localparam GEN1_H   = 6;
    localparam GEN1_PIX = GEN1_W * GEN1_H;

    localparam NUM_SLOTS = `NEXA_APB_NUM_SLOTS;

    wire [9:0]  dbg_led;
    wire [31:0] dbg_hex;
    wire        trap, bus_err;

    // ---------------- board debug I/O on APB slot 4 (outside the SoC) ----------------
    wire                 soc_rst_n;
    wire [31:0]          apb_paddr, apb_pwdata;
    wire [NUM_SLOTS-1:0] apb_psel;
    wire                 apb_penable, apb_pwrite;
    wire [3:0]           apb_pstrb;
    wire [31:0]          dbg_prdata;
    wire                 dbg_pready, dbg_pslverr;

    nexa_apb_dbgio u_dbgio (
        .clk(CLOCK_50), .rst_n(soc_rst_n),
        .psel(apb_psel[`NEXA_APB_GPIO]), .penable(apb_penable), .pwrite(apb_pwrite),
        .paddr(apb_paddr[11:0]), .pwdata(apb_pwdata), .pstrb(apb_pstrb),
        .prdata(dbg_prdata), .pready(dbg_pready), .pslverr(dbg_pslverr),
        .sw_i(SW), .led_o(dbg_led), .hex_o(dbg_hex)
    );

    // every other slot answers PREADY=1, PSLVERR=0, PRDATA=0
    wire [NUM_SLOTS-1:0]    ext_pready  = {NUM_SLOTS{1'b1}};
    wire [NUM_SLOTS-1:0]    ext_pslverr = {{(NUM_SLOTS-1){1'b0}}, dbg_pslverr} << `NEXA_APB_GPIO;
    wire [NUM_SLOTS*32-1:0] ext_prdata  = {{(NUM_SLOTS*32-32){1'b0}}, dbg_prdata} << (`NEXA_APB_GPIO*32);

    // ---------------- camera 0 (front) stand-in, pclk = CLOCK_50 / 2 ----------------
    reg pclk0_q = 1'b0;
    always @(posedge CLOCK_50) pclk0_q <= ~pclk0_q;

    reg [1:0] gen0_rst_q = 2'b00;                   // async assert, sync release
    always @(posedge pclk0_q or negedge KEY[0]) begin
        if (!KEY[0]) gen0_rst_q <= 2'b00;
        else         gen0_rst_q <= {gen0_rst_q[0], 1'b1};
    end

    wire       cam0_vsync, cam0_href;
    wire [7:0] cam0_data;

    nexa_dvp_gen #(.WIDTH(GEN_W), .HEIGHT(GEN_H), .H_GAP(16), .V_BLANK(4)) u_cam0_gen (
        .pclk(pclk0_q), .rst_n(gen0_rst_q[1]), .en_i(1'b1),
        .vsync_o(cam0_vsync), .href_o(cam0_href), .data_o(cam0_data)
    );

    // ---------------- camera 1 (down) stand-in, pclk = CLOCK_50 / 4 ----------------
    reg [1:0] pdiv1_q = 2'd0;
    always @(posedge CLOCK_50) pdiv1_q <= pdiv1_q + 2'd1;
    wire pclk1 = pdiv1_q[1];

    reg [1:0] gen1_rst_q = 2'b00;                   // async assert, sync release
    always @(posedge pclk1 or negedge KEY[0]) begin
        if (!KEY[0]) gen1_rst_q <= 2'b00;
        else         gen1_rst_q <= {gen1_rst_q[0], 1'b1};
    end

    wire       cam1_vsync, cam1_href;
    wire [7:0] cam1_data;

    nexa_dvp_gen #(.WIDTH(GEN1_W), .HEIGHT(GEN1_H), .H_GAP(16), .V_BLANK(4)) u_cam1_gen (
        .pclk(pclk1), .rst_n(gen1_rst_q[1]), .en_i(1'b1),
        .vsync_o(cam1_vsync), .href_o(cam1_href), .data_o(cam1_data)
    );

    // ---------------- SoC ----------------
    nexa_soc_min #(.ROM_INIT_FILE(FW_HEX), .CAM0_EXP_PIX(GEN_PIX), .CAM1_EXP_PIX(GEN1_PIX)) u_soc (
        .clk        (CLOCK_50),
        .rst_ext_n  (KEY[0]),
        .boot_mode_i(SW[1:0]),
        .ext_irq_i  (6'd0),
        .trap_o     (trap),
        .bus_err_o  (bus_err),
        .rst_n_o    (soc_rst_n),
        .apb_paddr_o  (apb_paddr),   .apb_psel_o   (apb_psel),
        .apb_penable_o(apb_penable), .apb_pwrite_o (apb_pwrite),
        .apb_pwdata_o (apb_pwdata),  .apb_pstrb_o  (apb_pstrb),
        .apb_pready_i (ext_pready),  .apb_pslverr_i(ext_pslverr),
        .apb_prdata_i (ext_prdata),
        .cam0_pclk_i (pclk0_q),
        .cam0_vsync_i(cam0_vsync),
        .cam0_href_i (cam0_href),
        .cam0_data_i (cam0_data),
        .cam1_pclk_i (pclk1),
        .cam1_vsync_i(cam1_vsync),
        .cam1_href_i (cam1_href),
        .cam1_data_i (cam1_data)
    );

    // heartbeat (~0.75 Hz toggle) proves clock and configuration
    reg [24:0] hb_q = 25'd0;
    always @(posedge CLOCK_50) hb_q <= hb_q + 25'd1;

    // sticky bus-error flag
    reg err_seen_q = 1'b0;
    always @(posedge CLOCK_50) begin
        if (!KEY[1])       err_seen_q <= 1'b0;
        else if (bus_err)  err_seen_q <= 1'b1;
    end

    assign LEDR = {hb_q[24], trap, err_seen_q, dbg_led[6:0]};

    nexa_hex7seg u_h0 (.d(dbg_hex[3:0]),   .seg(HEX0));
    nexa_hex7seg u_h1 (.d(dbg_hex[7:4]),   .seg(HEX1));
    nexa_hex7seg u_h2 (.d(dbg_hex[11:8]),  .seg(HEX2));
    nexa_hex7seg u_h3 (.d(dbg_hex[15:12]), .seg(HEX3));
    nexa_hex7seg u_h4 (.d(dbg_hex[19:16]), .seg(HEX4));
    nexa_hex7seg u_h5 (.d(dbg_hex[23:20]), .seg(HEX5));

endmodule
