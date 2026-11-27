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
//                .qpf): "test_bus.hex" or "test_cam.hex".
//                The generator frame (16 x 12 = 192 pixels) must match
//                test_cam.c and the CAM_EXP_PIX parameter.
//                pclk_q is a divide-by-2 register clock (test only). With a
//                real camera, drive cam_pclk_i from the sensor PCLK pin.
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

    localparam FW_HEX   = "../../../soc/fw/build/test_npu.hex";
    localparam GEN_W    = 16;
    localparam GEN_H    = 12;
    localparam GEN_PIX  = GEN_W * GEN_H;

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

    // ---------------- camera stand-in (pclk = CLOCK_50 / 2) ----------------
    reg pclk_q = 1'b0;
    always @(posedge CLOCK_50) pclk_q <= ~pclk_q;

    reg [1:0] gen_rst_q = 2'b00;                    // async assert, sync release
    always @(posedge pclk_q or negedge KEY[0]) begin
        if (!KEY[0]) gen_rst_q <= 2'b00;
        else         gen_rst_q <= {gen_rst_q[0], 1'b1};
    end

    wire       cam_vsync, cam_href;
    wire [7:0] cam_data;

    nexa_dvp_gen #(.WIDTH(GEN_W), .HEIGHT(GEN_H), .H_GAP(16), .V_BLANK(4)) u_cam_gen (
        .pclk(pclk_q), .rst_n(gen_rst_q[1]), .en_i(1'b1),
        .vsync_o(cam_vsync), .href_o(cam_href), .data_o(cam_data)
    );

    // ---------------- SoC ----------------
    nexa_soc_min #(.ROM_INIT_FILE(FW_HEX), .CAM_EXP_PIX(GEN_PIX)) u_soc (
        .clk        (CLOCK_50),
        .rst_ext_n  (KEY[0]),
        .boot_mode_i(SW[1:0]),
        .trap_o     (trap),
        .bus_err_o  (bus_err),
        .rst_n_o    (soc_rst_n),
        .apb_paddr_o  (apb_paddr),   .apb_psel_o   (apb_psel),
        .apb_penable_o(apb_penable), .apb_pwrite_o (apb_pwrite),
        .apb_pwdata_o (apb_pwdata),  .apb_pstrb_o  (apb_pstrb),
        .apb_pready_i (ext_pready),  .apb_pslverr_i(ext_pslverr),
        .apb_prdata_i (ext_prdata),
        .cam_pclk_i (pclk_q),
        .cam_vsync_i(cam_vsync),
        .cam_href_i (cam_href),
        .cam_data_i (cam_data)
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
