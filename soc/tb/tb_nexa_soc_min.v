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
    parameter DBG_CHECK        = 0;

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

    wire [3:0] esc_pins;
    wire       motor_en, fs_active, wdt_rst_req;
    wire [1:0] fs_action;
    wire       uart0_txd, uart1_txd, uart1_rts_n, gps_txd;
    reg        dbg_rxd = 1'b1;
    wire       dbg_txd;
    wire       sd_cke, sd_cs_n, sd_ras_n, sd_cas_n, sd_we_n, sd_dq_oe, sd_init_done;
    wire [1:0] sd_ba, sd_dqm;
    wire [12:0] sd_addr;
    wire [15:0] sd_dq_o, sd_dq_m_o;
    wire        sd_dq_m_oe;
    wire [15:0] sd_dq_bus = sd_dq_oe ? sd_dq_o : (sd_dq_m_oe ? sd_dq_m_o : 16'hZZZZ);
    wire       adc_pd, adc_smp;
    wire [2:0] adc_ch;
    wire [11:0] adc_dac;
    wire       i2c_m_scl_oe, i2c_m_sda_oe, i2c_s_scl_oe, i2c_s_sda_oe;
    wire       i2c_scl_bus = ~(i2c_m_scl_oe | i2c_s_scl_oe);
    wire       i2c_sda_bus = ~(i2c_m_sda_oe | i2c_s_sda_oe);
    wire       pwr_sleep, sw_rst_req;
    wire [15:0] clk_en_bus;
    wire [3:0] pwr_sw, pwr_iso, pwr_ret;
    reg  [3:0] pwr_ack_q = 4'hF;
    always @(posedge clk or negedge rst_ext_n) begin
        if (!rst_ext_n) pwr_ack_q <= 4'hF;
        else            pwr_ack_q <= pwr_sw;
    end
    wire       flash_sck, flash_mosi, flash_miso;
    wire [1:0] flash_cs_n;
    wire [15:0] gpio_o_bus, gpio_oe_bus, gpio_pu_bus, gpio_pd_bus;

    nexa_soc_min #(
        .CLK_HZ(100_000_000),
        .ROM_INIT_FILE(FW_HEX),
        .CAM0_EXP_PIX(192),
        .CAM1_EXP_PIX(48),
        .DBG_BIT_DIV(15),
        .SDRAM_INIT_WAIT(16)
    ) dut (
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
        .cam1_data_i (cam1_data),
        .imu_scl_oe_o(), .imu_sda_oe_o(), .imu_scl_i(1'b1), .imu_sda_i(1'b1),
        .imu_spi_sck_o(), .imu_spi_mosi_o(), .imu_spi_cs_n_o(), .imu_spi_miso_i(1'b0),
        .imu_int_i(1'b0),
        .esc_pin_o(esc_pins),
        .rc_in_i(1'b0),
        .fs_flt_i(4'd0), .fs_prearm_i(4'hF),
        .motor_en_o(motor_en), .fs_action_o(fs_action),
        .fs_active_o(fs_active), .wdt_rst_req_o(wdt_rst_req),
        .uart0_rxd_i(uart0_txd), .uart0_txd_o(uart0_txd),
        .uart1_rxd_i(uart1_txd), .uart1_txd_o(uart1_txd),
        .uart1_cts_n_i(uart1_rts_n), .uart1_rts_n_o(uart1_rts_n),
        .gps_rxd_i(gps_txd), .gps_txd_o(gps_txd),
        .dbg_rxd_i(dbg_rxd), .dbg_txd_o(dbg_txd),
        .sdram_cke_o(sd_cke), .sdram_cs_n_o(sd_cs_n), .sdram_ras_n_o(sd_ras_n),
        .sdram_cas_n_o(sd_cas_n), .sdram_we_n_o(sd_we_n),
        .sdram_ba_o(sd_ba), .sdram_addr_o(sd_addr), .sdram_dqm_o(sd_dqm),
        .sdram_dq_i(sd_dq_bus), .sdram_dq_o(sd_dq_o), .sdram_dq_oe_o(sd_dq_oe),
        .sdram_init_done_o(sd_init_done),
        .adc_pd_o(adc_pd), .adc_smp_o(adc_smp),
        .adc_ch_o(adc_ch), .adc_dac_o(adc_dac), .adc_cmp_i(1'b0),
        .i2c_scl_oe_o(i2c_m_scl_oe), .i2c_sda_oe_o(i2c_m_sda_oe),
        .i2c_scl_i(i2c_scl_bus), .i2c_sda_i(i2c_sda_bus),
        .pwr_sleep_o(pwr_sleep), .sw_rst_req_o(sw_rst_req), .clk_en_o(clk_en_bus),
        .pwr_sw_o(pwr_sw), .pwr_iso_o(pwr_iso), .pwr_ret_o(pwr_ret), .pwr_ack_i(pwr_ack_q),
        .flash_sck_o(flash_sck), .flash_mosi_o(flash_mosi),
        .flash_cs_n_o(flash_cs_n), .flash_miso_i(flash_miso),
        .gpio_i(gpio_o_bus), .gpio_o(gpio_o_bus),
        .gpio_oe_o(gpio_oe_bus), .gpio_pu_o(gpio_pu_bus), .gpio_pd_o(gpio_pd_bus)
    );

    tb_nexa_flash_model #(.MEM_BYTES(4096), .JEDEC_ID(24'hEF4016)) u_flash_ext (
        .cs_n_i(flash_cs_n[0]), .sck_i(flash_sck), .mosi_i(flash_mosi), .miso_o(flash_miso)
    );

    tb_nexa_i2c_slave #(.DEV_ADDR(7'h76)) u_i2c_slv (
        .clk(clk), .rst_n(soc_rst_n),
        .scl_i(i2c_scl_bus), .sda_i(i2c_sda_bus),
        .scl_oe_o(i2c_s_scl_oe), .sda_oe_o(i2c_s_sda_oe),
        .stretch_cycles_i(16'd0), .nack_data_i(1'b0)
    );

    nexa_sdram_model #(
        .DQ_W(16), .BA_W(2), .ROW_W(13), .COL_W(10), .MEM_WORDS(16384)
    ) u_sdram_ext (
        .clk(clk), .cke_i(sd_cke), .cs_n_i(sd_cs_n), .ras_n_i(sd_ras_n),
        .cas_n_i(sd_cas_n), .we_n_i(sd_we_n), .ba_i(sd_ba), .addr_i(sd_addr),
        .dqm_i(sd_dqm), .dq_i(sd_dq_bus), .dq_o(sd_dq_m_o), .dq_oe_o(sd_dq_m_oe)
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

    // ---------------- optional UART -> AXI debug bridge test tasks ----------------
    task dbg_send_byte;
        input [7:0] b;
        integer k;
        begin
            dbg_rxd = 1'b0;
            repeat (16) @(posedge clk);
            for (k = 0; k < 8; k = k + 1) begin
                dbg_rxd = b[k];
                repeat (16) @(posedge clk);
            end
            dbg_rxd = 1'b1;
            repeat (16) @(posedge clk);
        end
    endtask

    task dbg_recv_byte;
        output [7:0] b;
        integer k, t;
        reg [7:0] tmp;
        begin
            t = 0;
            while (dbg_txd !== 1'b0 && t < 5000) begin @(posedge clk); t = t + 1; end
            if (t >= 5000) begin $display("FAIL: dbg_txd timeout"); $finish; end
            repeat (8) @(posedge clk);
            for (k = 0; k < 8; k = k + 1) begin
                repeat (16) @(posedge clk);
                tmp[k] = dbg_txd;
            end
            repeat (16) @(posedge clk);
            b = tmp;
        end
    endtask

    reg [7:0]  db0, db1, db2, db3, db4, db5;
    reg [31:0] dbg_val;

    // ---------------- sequence ----------------
    integer cyc;
    initial begin
        result = 32'd0;
        repeat (10) @(posedge clk);
        rst_ext_n = 1'b1;

        if (DBG_CHECK) begin
            repeat (10) @(posedge clk);
            // 1. Read SYSCTRL CHIP_ID (0x4000_0000) via UART->AXI while CPU runs
            dbg_send_byte(8'h55); dbg_send_byte(8'h02);
            dbg_send_byte(8'h00); dbg_send_byte(8'h00); dbg_send_byte(8'h00); dbg_send_byte(8'h40);
            dbg_recv_byte(db0); dbg_recv_byte(db1);
            dbg_recv_byte(db2); dbg_recv_byte(db3); dbg_recv_byte(db4); dbg_recv_byte(db5);
            dbg_val = {db5, db4, db3, db2};
            if (db0 !== 8'hAA || db1 !== 8'h00 || dbg_val !== 32'h4E45_5841) begin
                $display("FAIL: DBG RD32 SYSCTRL got=%08x (ack=%02x resp=%02x)", dbg_val, db0, db1);
                $finish;
            end
            // 2. Write & read back SRAM scratch word (0x1000_0040) via UART->AXI
            dbg_send_byte(8'h55); dbg_send_byte(8'h03); dbg_send_byte(8'h0F);
            dbg_send_byte(8'h40); dbg_send_byte(8'h00); dbg_send_byte(8'h00); dbg_send_byte(8'h10);
            dbg_send_byte(8'h78); dbg_send_byte(8'h56); dbg_send_byte(8'h34); dbg_send_byte(8'h12);
            dbg_recv_byte(db0); dbg_recv_byte(db1);
            if (db0 !== 8'hAA || db1 !== 8'h00) begin
                $display("FAIL: DBG WR32 SRAM ack=%02x resp=%02x", db0, db1);
                $finish;
            end
            dbg_send_byte(8'h55); dbg_send_byte(8'h02);
            dbg_send_byte(8'h40); dbg_send_byte(8'h00); dbg_send_byte(8'h00); dbg_send_byte(8'h10);
            dbg_recv_byte(db0); dbg_recv_byte(db1);
            dbg_recv_byte(db2); dbg_recv_byte(db3); dbg_recv_byte(db4); dbg_recv_byte(db5);
            dbg_val = {db5, db4, db3, db2};
            if (dbg_val !== 32'h1234_5678) begin
                $display("FAIL: DBG RD32 SRAM got=%08x exp=12345678", dbg_val);
                $finish;
            end
            $display("DBG_BRIDGE: UART->AXI SYSCTRL & SRAM R/W OK");
        end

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
