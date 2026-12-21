//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_imu.v
//  Module      : nexa_imu
//  Description : IMU interface of the fast flight loop for an inertial sensor on
//                I2C OR on SPI (selected by CTRL.BUS), so the sensor can be changed
//                (MPU-6050 on a GY-521 board today, MPU-6500 / ICM-42688 over SPI
//                tomorrow) by writing registers only. It
//                  1. reads the WHO_AM_I register and compares it with EXP_ID,
//                  2. writes a programmable table of configuration registers,
//                  3. reads the gyro (and optionally accel + temperature) in one burst
//                     whenever the sensor signals "data ready" on its INT pin, or an
//                     internal timer fires,
//                  4. remaps / inverts the axes, subtracts per-axis offsets and puts the
//                     three rates on the sample bus (the input of the prefilter).
//                No CPU is involved after the setup.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Structure   : nexa_imu (registers, trigger, sequencer, data parsing)
//                  nexa_imu_txn        register-transaction engine (bus neutral)
//                  nexa_i2c_master / nexa_spi_master   byte-command bus masters
//                HAS_I2C / HAS_SPI = 0 removes a bus (smaller area).
//  Sample bus  : out_valid_o (1-clock pulse) with out_data_o = {z, y, x}, 16-bit
//                signed, in the LSBs of the sensor range. With ACC_OFF / TMP_OFF set,
//                acc_data_o = {z, y, x} and temp_o are updated at the same time and
//                acc_valid_o pulses with out_valid_o.
//  Pins        : I2C open-drain: scl_oe_o / sda_oe_o = 1 pulls the line low (needs
//                pull-ups, the GY-521 has them; DE10 GPIO is 3.3 V). SPI: spi_sck_o,
//                spi_mosi_o, spi_cs_n_o, spi_miso_i. int_i = the sensor INT pin.
//  Registers   : APB slave, byte offsets
//                0x00 CTRL     [0] EN  [1] INIT (write 1: run the init again)
//                              [2] TRIG_TMR (trigger from the timer instead of INT)
//                              [3] BUS (0 = I2C, 1 = SPI)  [4] CPOL  [5] CPHA (SPI mode)
//                              [6] ENDIAN (0: high byte first, 1: low byte first)
//                0x04 STATUS   [0] BUSY  [1] INIT_DONE (RO)  [2] ID_ERR  [3] NACK_ERR
//                              [4] OVERRUN seen (the last three are W1C)
//                0x08 I2C_DIV  SCL = clk / (4 * (I2C_DIV + 1))          default 400 kHz
//                0x0C SPI_DIV  SCK = clk / (2 * (SPI_DIV + 1)) for setup   default 1 MHz
//                0x10 ADDR     7-bit I2C device address (default 0x68; AD0 = 1: 0x69)
//                0x14 EXP_ID   expected WHO_AM_I value (default 0x68)
//                0x18 WHOAMI   value read from the sensor (RO)
//                0x1C WHO_REG  register address of WHO_AM_I (default 0x75)
//                0x20 TIMER    clocks between reads when TRIG_TMR = 1 (default 1 kHz)
//                0x24 SETTLE   wait before the first access and before running (clocks)
//                0x28 SAMPLES  samples delivered (RO)   0x2C OVERRUN  triggers lost (RO)
//                0x30 NACKS    slave not acknowledging (RO)   0x34 INFO [7:0] version,
//                              [8] HAS_I2C, [9] HAS_SPI (RO)
//                0x38 INIT_CNT number of entries used in the init table (0..8)
//                0x3C REMAP    [1:0] source of out axis 0 (0 x, 1 y, 2 z), [2] invert;
//                              [5:4] / [6] axis 1; [9:8] / [10] axis 2
//                0x40 + 4a     GOFF[a]  signed value subtracted from output axis a
//                0x4C SPI_CFG  [7:0] RD_OR (default 0x80: ORed on the address of a read)
//                              [15:8] WR_AND (default 0x7F)  [17:16] DUMMY bytes in a read
//                0x50 BURST_REG first register of the burst read (default 0x43)
//                0x54 BURST    [4:0] LEN (bytes, 1..16)  [11:8] GYR_OFF  [15:12] ACC_OFF
//                              [19:16] TMP_OFF (offsets inside the burst, 15 = not present;
//                              OFF + 6 (2 for temp) must stay inside LEN)
//                0x58 SPI_DIV_RUN  SCK divider used for the burst read (default 8.3 MHz); at
//                              least 2, because MISO goes through a two-flop synchroniser
//                0x80 + 4k     INIT[k]  [15:8] register, [7:0] value
//                0xC0 + 4a     GYRO[a]  last output (RO)   0xD0 + 4a  ACC[a] (RO)
//                0xE0 TEMP     raw temperature (RO)
//  Defaults    : MPU-6050 over I2C, gyro only: BURST_REG 0x43, LEN 6, GYR_OFF 0, big-endian;
//                INIT = PWR_MGMT_1 0x01, SMPLRT_DIV 7, CONFIG 0x00, GYRO_CONFIG 0x18
//                (+-2000 dps, 16.4 LSB per deg/s), ACCEL_CONFIG 0x10 (+-8 g), INT_ENABLE 0x01
//                -> 1 kHz data ready on INT. Accel + temp + gyro of the MPU-6050 in one
//                burst: BURST_REG 0x3B, LEN 14, ACC_OFF 0, TMP_OFF 6, GYR_OFF 8.
//                SPI sensors (check the datasheet of your part): MPU-6500 / MPU-6000:
//                BUS = 1, CPOL = CPHA = 1, EXP_ID 0x70 / 0x68, add USER_CTRL 0x6A = 0x10
//                to the init table (I2C off). ICM-42688-P: EXP_ID 0x47, PWR_MGMT0 0x4E,
//                INT_SOURCE0 0x65 = 0x08, BURST_REG 0x1D, LEN 14, TMP_OFF 0, ACC_OFF 2,
//                GYR_OFF 8.
//  Notes       : - I2C limits the loop rate: a 6-byte burst at 400 kHz takes about 0.25 ms
//                  (use up to ~2 kHz); SPI allows the full 8 kHz.
//                - If an I2C slave does not acknowledge, the transaction is aborted with a
//                  STOP, NACK_ERR is set and the sample is dropped; the next trigger
//                  tries again. A wrong WHO_AM_I stops the init (ID_ERR) until INIT is
//                  written again.
//                - CPOL, CPHA, the dividers and BUS may change only while EN = 0.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_imu #(
    parameter CLK_HZ  = 50_000_000,
    parameter HAS_I2C = 1,
    parameter HAS_SPI = 1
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

    // ---------------- sensor pins ----------------
    output wire                 scl_oe_o,
    output wire                 sda_oe_o,
    input  wire                 scl_i,
    input  wire                 sda_i,

    output wire                 spi_sck_o,
    output wire                 spi_mosi_o,
    output wire                 spi_cs_n_o,
    input  wire                 spi_miso_i,

    input  wire                 int_i,

    // ---------------- sample bus ----------------
    output reg                  out_valid_o,
    output wire [47:0]          out_data_o,
    output reg                  acc_valid_o,
    output wire [47:0]          acc_data_o,
    output wire [15:0]          temp_o,
    output wire                 ready_o            // init done, sampling
);

    localparam [7:0]  VERSION = 8'd1;
    localparam [15:0] DEF_DIV = ((CLK_HZ + 1599999) / 1600000) - 1;
    localparam [15:0] DEF_SPI = (CLK_HZ / 2000000 > 0) ? (CLK_HZ / 2000000 - 1) : 16'd1;   // 1 MHz
    localparam [15:0] DEF_RUN = (CLK_HZ / 16000000 > 1) ? (CLK_HZ / 16000000) : 16'd2;     // about 8 MHz
    localparam [23:0] DEF_TMR = CLK_HZ / 1000;
    localparam [23:0] DEF_SET = CLK_HZ / 20;

    localparam [3:0] M_OFF = 4'd0, M_W1 = 4'd1, M_ID = 4'd2, M_INIT = 4'd3, M_W2 = 4'd4,
                     M_RUN = 4'd5, M_READ = 4'd6, M_ERR = 4'd7;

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
    reg [3:0]  m_q;
    reg        en_q, trtmr_q, bus_q, cpol_q, cpha_q, endian_q;
    reg        initdone_q, iderr_q, nackerr_q, ovr_q, initreq_q, burst_q;
    reg [15:0] i2cdiv_q, spidiv_q, spirun_q;
    reg [6:0]  addr_q;
    reg [7:0]  expid_q, whoami_q, whoreg_q, burstreg_q;
    reg [23:0] tmr_q, tmrcnt_q, settle_q, wcnt_q;
    reg [15:0] samples_q, overrun_q, nacks_q;
    reg [3:0]  initcnt_q, k_q;
    reg [10:0] remap_q;
    reg [7:0]  rdor_q, wrand_q;
    reg [1:0]  dummy_q;
    reg [4:0]  blen_q;
    reg [3:0]  gyro_off_q, acc_off_q, tmp_off_q;
    reg signed [15:0] goff_q [0:2];
    reg [15:0] init_q [0:7];

    reg signed [15:0] gyro_q [0:2];
    reg signed [15:0] acc_q  [0:2];
    reg signed [15:0] temp_q;

    reg [2:0]  int_s;
    wire       drdy_rise = int_s[1] & ~int_s[2];

    wire bus_eff = (HAS_SPI != 0) && ((HAS_I2C == 0) || bus_q);       // 1 = SPI in use

    //==========================================================================
    // transaction engine and the two bus masters
    //==========================================================================
    reg         tx_go_q, tx_kind_q;
    reg  [7:0]  tx_reg_q, tx_val_q;
    reg  [4:0]  tx_len_q;
    wire        tx_busy, tx_done, tx_ok, tx_nack;
    wire [127:0] rbuf;

    wire        m_valid, m_ready, m_done, m_ack;
    wire [2:0]  m_cmd;
    wire [7:0]  m_wdata, m_rdata;

    nexa_imu_txn u_txn (
        .clk(clk), .rst_n(rst_n),
        .bus_spi_i(bus_eff), .addr_i(addr_q), .rd_or_i(rdor_q), .wr_and_i(wrand_q), .dummy_i(dummy_q),
        .go_i(tx_go_q), .kind_i(tx_kind_q), .reg_i(tx_reg_q), .val_i(tx_val_q), .len_i(tx_len_q),
        .busy_o(tx_busy), .done_o(tx_done), .ok_o(tx_ok), .nack_o(tx_nack), .rbuf_o(rbuf),
        .m_valid_o(m_valid), .m_cmd_o(m_cmd), .m_wdata_o(m_wdata),
        .m_ready_i(m_ready), .m_done_i(m_done), .m_rdata_i(m_rdata), .m_ack_i(m_ack)
    );

    wire        i2c_ready, i2c_done, i2c_ack, i2c_busy;
    wire [7:0]  i2c_rdata;
    wire        spi_ready, spi_done, spi_ack, spi_busy;
    wire [7:0]  spi_rdata;

    generate
        if (HAS_I2C != 0) begin : g_i2c
            nexa_i2c_master u_i2c (
                .clk(clk), .rst_n(rst_n), .div_i(i2cdiv_q),
                .cmd_valid_i(m_valid & ~bus_eff), .cmd_i(m_cmd), .wdata_i(m_wdata), .cmd_ready_o(i2c_ready),
                .done_o(i2c_done), .rdata_o(i2c_rdata), .ack_o(i2c_ack), .busy_o(i2c_busy),
                .scl_oe_o(scl_oe_o), .sda_oe_o(sda_oe_o), .scl_i(scl_i), .sda_i(sda_i)
            );
        end else begin : g_no_i2c
            assign i2c_ready = 1'b0; assign i2c_done = 1'b0; assign i2c_ack = 1'b0;
            assign i2c_busy = 1'b0;  assign i2c_rdata = 8'd0;
            assign scl_oe_o = 1'b0;  assign sda_oe_o = 1'b0;
        end
        if (HAS_SPI != 0) begin : g_spi
            nexa_spi_master u_spi (
                .clk(clk), .rst_n(rst_n), .div_i(burst_q ? spirun_q : spidiv_q), .cpol_i(cpol_q), .cpha_i(cpha_q),
                .cmd_valid_i(m_valid & bus_eff), .cmd_i(m_cmd), .wdata_i(m_wdata), .cmd_ready_o(spi_ready),
                .done_o(spi_done), .rdata_o(spi_rdata), .ack_o(spi_ack), .busy_o(spi_busy),
                .sck_o(spi_sck_o), .mosi_o(spi_mosi_o), .cs_n_o(spi_cs_n_o), .miso_i(spi_miso_i)
            );
        end else begin : g_no_spi
            assign spi_ready = 1'b0; assign spi_done = 1'b0; assign spi_ack = 1'b0;
            assign spi_busy = 1'b0;  assign spi_rdata = 8'd0;
            assign spi_sck_o = 1'b0; assign spi_mosi_o = 1'b0; assign spi_cs_n_o = 1'b1;
        end
    endgenerate

    assign m_ready = bus_eff ? spi_ready : i2c_ready;
    assign m_done  = bus_eff ? spi_done  : i2c_done;
    assign m_ack   = bus_eff ? spi_ack   : i2c_ack;
    assign m_rdata = bus_eff ? spi_rdata : i2c_rdata;

    //==========================================================================
    // burst parsing
    //==========================================================================
    function [15:0] rd16;
        input [127:0] b;
        input [4:0]   off;
        input         little;
        reg [7:0] b0, b1;
        begin
            b0   = b[off*8 +: 8];
            b1   = b[(off + 5'd1)*8 +: 8];
            rd16 = little ? {b1, b0} : {b0, b1};
        end
    endfunction

    function signed [15:0] pick;
        input signed [15:0] x, y, z;
        input [1:0] sel;
        input       inv;
        input signed [15:0] off;
        reg signed [16:0] v;
        reg signed [17:0] r;
        begin
            case (sel)
                2'd0:    v = x;
                2'd1:    v = y;
                default: v = z;
            endcase
            r = inv ? -v : v;
            r = r - off;
            if (r > 18'sd32767)       pick = 16'sh7FFF;
            else if (r < -18'sd32768) pick = 16'sh8000;
            else                      pick = r[15:0];
        end
    endfunction

    wire signed [15:0] gx = rd16(rbuf, {1'b0, gyro_off_q},               endian_q);
    wire signed [15:0] gy = rd16(rbuf, {1'b0, gyro_off_q} + 5'd2,        endian_q);
    wire signed [15:0] gz = rd16(rbuf, {1'b0, gyro_off_q} + 5'd4,        endian_q);

    wire signed [15:0] o0 = pick(gx, gy, gz, remap_q[1:0],  remap_q[2],  goff_q[0]);
    wire signed [15:0] o1 = pick(gx, gy, gz, remap_q[5:4],  remap_q[6],  goff_q[1]);
    wire signed [15:0] o2 = pick(gx, gy, gz, remap_q[9:8],  remap_q[10], goff_q[2]);

    assign out_data_o = {gyro_q[2], gyro_q[1], gyro_q[0]};
    assign acc_data_o = {acc_q[2], acc_q[1], acc_q[0]};
    assign temp_o     = temp_q;
    assign ready_o    = initdone_q & (m_q == M_RUN || m_q == M_READ);

    integer i, j;

    wire trig = trtmr_q ? (tmrcnt_q == 24'd0) : drdy_rise;

    //==========================================================================
    // main FSM
    //==========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            m_q        <= M_OFF;
            en_q       <= 1'b0;  trtmr_q <= 1'b0;  bus_q <= 1'b0;
            cpol_q     <= 1'b1;  cpha_q <= 1'b1;   endian_q <= 1'b0;
            initdone_q <= 1'b0;  iderr_q <= 1'b0;  nackerr_q <= 1'b0;  ovr_q <= 1'b0;
            initreq_q  <= 1'b0;  burst_q <= 1'b0;
            addr_q     <= 7'h68;
            i2cdiv_q   <= DEF_DIV;
            spidiv_q   <= DEF_SPI;
            spirun_q   <= DEF_RUN;
            tmr_q      <= DEF_TMR;
            tmrcnt_q   <= 24'd0;
            settle_q   <= DEF_SET;
            wcnt_q     <= 24'd0;
            expid_q    <= 8'h68;
            whoami_q   <= 8'h00;
            whoreg_q   <= 8'h75;
            burstreg_q <= 8'h43;
            samples_q  <= 16'd0;  overrun_q <= 16'd0;  nacks_q <= 16'd0;
            initcnt_q  <= 4'd6;
            k_q        <= 4'd0;
            remap_q    <= 11'h210;                      // identity: x -> 0, y -> 1, z -> 2, no inversion
            rdor_q     <= 8'h80;
            wrand_q    <= 8'h7F;
            dummy_q    <= 2'd0;
            blen_q     <= 5'd6;
            gyro_off_q <= 4'd0;  acc_off_q <= 4'd15;  tmp_off_q <= 4'd15;
            int_s      <= 3'b000;
            tx_go_q    <= 1'b0;  tx_kind_q <= 1'b0;
            tx_reg_q   <= 8'd0;  tx_val_q <= 8'd0;  tx_len_q <= 5'd1;
            out_valid_o <= 1'b0; acc_valid_o <= 1'b0;
            temp_q     <= 16'sd0;
            for (i = 0; i < 3; i = i + 1) begin
                goff_q[i] <= 16'sd0;
                gyro_q[i] <= 16'sd0;
                acc_q[i]  <= 16'sd0;
            end
            // MPU-6050 defaults
            init_q[0] <= {8'h6B, 8'h01};     // PWR_MGMT_1: wake, clock = gyro X PLL
            init_q[1] <= {8'h19, 8'h07};     // SMPLRT_DIV: 8 kHz / 8 = 1 kHz
            init_q[2] <= {8'h1A, 8'h00};     // CONFIG: DLPF off (256 Hz, 8 kHz)
            init_q[3] <= {8'h1B, 8'h18};     // GYRO_CONFIG: +-2000 dps
            init_q[4] <= {8'h1C, 8'h10};     // ACCEL_CONFIG: +-8 g
            init_q[5] <= {8'h38, 8'h01};     // INT_ENABLE: data ready
            init_q[6] <= 16'h0000;
            init_q[7] <= 16'h0000;
        end else begin
            out_valid_o <= 1'b0;
            acc_valid_o <= 1'b0;
            tx_go_q     <= 1'b0;
            int_s       <= {int_s[1:0], int_i};

            // ---------------- register writes ----------------
            if (reg_wr) begin
                case (widx)
                    10'd0: if (reg_wstrb[0]) begin
                        en_q     <= reg_wdata[0];
                        if (reg_wdata[1]) initreq_q <= 1'b1;
                        trtmr_q  <= reg_wdata[2];
                        bus_q    <= reg_wdata[3];
                        cpol_q   <= reg_wdata[4];
                        cpha_q   <= reg_wdata[5];
                        endian_q <= reg_wdata[6];
                    end
                    10'd1: if (reg_wstrb[0]) begin
                        if (reg_wdata[2]) iderr_q   <= 1'b0;
                        if (reg_wdata[3]) nackerr_q <= 1'b0;
                        if (reg_wdata[4]) ovr_q     <= 1'b0;
                    end
                    10'd2:  i2cdiv_q <= merge({16'd0, i2cdiv_q}, reg_wdata, reg_wstrb);
                    10'd3:  spidiv_q <= merge({16'd0, spidiv_q}, reg_wdata, reg_wstrb);
                    10'd4:  addr_q   <= reg_wstrb[0] ? reg_wdata[6:0] : addr_q;
                    10'd5:  expid_q  <= reg_wstrb[0] ? reg_wdata[7:0] : expid_q;
                    10'd7:  whoreg_q <= reg_wstrb[0] ? reg_wdata[7:0] : whoreg_q;
                    10'd8:  tmr_q    <= merge({8'd0, tmr_q},      reg_wdata, reg_wstrb);
                    10'd9:  settle_q <= merge({8'd0, settle_q},   reg_wdata, reg_wstrb);
                    10'd14: initcnt_q <= reg_wstrb[0] ? ((reg_wdata[3:0] > 4'd8) ? 4'd8 : reg_wdata[3:0]) : initcnt_q;
                    10'd15: remap_q  <= merge({21'd0, remap_q},   reg_wdata, reg_wstrb);
                    10'd16: goff_q[0] <= merge({16'd0, goff_q[0]}, reg_wdata, reg_wstrb);
                    10'd17: goff_q[1] <= merge({16'd0, goff_q[1]}, reg_wdata, reg_wstrb);
                    10'd18: goff_q[2] <= merge({16'd0, goff_q[2]}, reg_wdata, reg_wstrb);
                    10'd19: begin
                        if (reg_wstrb[0]) rdor_q  <= reg_wdata[7:0];
                        if (reg_wstrb[1]) wrand_q <= reg_wdata[15:8];
                        if (reg_wstrb[2]) dummy_q <= reg_wdata[17:16];
                    end
                    10'd20: burstreg_q <= reg_wstrb[0] ? reg_wdata[7:0] : burstreg_q;
                    10'd21: begin
                        if (reg_wstrb[0]) blen_q <= (reg_wdata[4:0] == 5'd0) ? 5'd1 : ((reg_wdata[4:0] > 5'd16) ? 5'd16 : reg_wdata[4:0]);
                        if (reg_wstrb[1]) begin gyro_off_q <= reg_wdata[11:8]; acc_off_q <= reg_wdata[15:12]; end
                        if (reg_wstrb[2]) tmp_off_q <= reg_wdata[19:16];
                    end
                    10'd22: spirun_q <= merge({16'd0, spirun_q}, reg_wdata, reg_wstrb);
                    default: ;
                endcase
                for (i = 0; i < 8; i = i + 1)
                    if (widx == (10'd32 + i)) init_q[i] <= merge({16'd0, init_q[i]}, reg_wdata, reg_wstrb);
            end

            // ---------------- trigger timer ----------------
            if (tmrcnt_q == 24'd0) tmrcnt_q <= (tmr_q == 24'd0) ? 24'd0 : (tmr_q - 24'd1);
            else                   tmrcnt_q <= tmrcnt_q - 24'd1;

            if (tx_nack) begin nacks_q <= nacks_q + 16'd1; nackerr_q <= 1'b1; end

            // ---------------- top FSM ----------------
            case (m_q)
                M_OFF: begin
                    initdone_q <= 1'b0;
                    burst_q    <= 1'b0;
                    if (en_q) begin
                        initreq_q <= 1'b0;
                        wcnt_q    <= settle_q;
                        m_q       <= M_W1;
                    end
                end

                M_W1: begin                                         // wait for the sensor power-up
                    if (!en_q) m_q <= M_OFF;
                    else if (wcnt_q == 24'd0) begin
                        tx_kind_q <= 1'b0; tx_reg_q <= whoreg_q; tx_len_q <= 5'd1; tx_go_q <= 1'b1;
                        burst_q   <= 1'b0;
                        m_q       <= M_ID;
                    end else wcnt_q <= wcnt_q - 24'd1;
                end

                M_ID: begin
                    if (tx_done) begin
                        if (!tx_ok) m_q <= M_ERR;
                        else begin
                            whoami_q <= rbuf[7:0];
                            if (rbuf[7:0] != expid_q) begin iderr_q <= 1'b1; m_q <= M_ERR; end
                            else if (initcnt_q == 4'd0) begin wcnt_q <= settle_q; m_q <= M_W2; end
                            else begin
                                k_q       <= 4'd0;
                                tx_kind_q <= 1'b1; tx_reg_q <= init_q[0][15:8]; tx_val_q <= init_q[0][7:0];
                                tx_go_q   <= 1'b1;
                                m_q       <= M_INIT;
                            end
                        end
                    end
                end

                M_INIT: begin
                    if (tx_done) begin
                        if (!tx_ok) m_q <= M_ERR;
                        else if (k_q + 4'd1 >= initcnt_q) begin wcnt_q <= settle_q; m_q <= M_W2; end
                        else begin
                            k_q       <= k_q + 4'd1;
                            tx_reg_q  <= init_q[k_q + 4'd1][15:8];
                            tx_val_q  <= init_q[k_q + 4'd1][7:0];
                            tx_kind_q <= 1'b1;
                            tx_go_q   <= 1'b1;
                        end
                    end
                end

                M_W2: begin                                         // let the gyro settle
                    if (!en_q) m_q <= M_OFF;
                    else if (wcnt_q == 24'd0) begin initdone_q <= 1'b1; m_q <= M_RUN; end
                    else wcnt_q <= wcnt_q - 24'd1;
                end

                M_RUN: begin
                    if (!en_q) m_q <= M_OFF;
                    else if (initreq_q) begin
                        initreq_q <= 1'b0; initdone_q <= 1'b0;
                        wcnt_q <= settle_q; m_q <= M_W1;
                    end else if (trig) begin
                        tx_kind_q <= 1'b0;
                        tx_reg_q  <= burstreg_q;
                        tx_len_q  <= blen_q;
                        tx_go_q   <= 1'b1;
                        burst_q   <= 1'b1;
                        m_q       <= M_READ;
                    end
                end

                M_READ: begin
                    if (trig) begin overrun_q <= overrun_q + 16'd1; ovr_q <= 1'b1; end
                    if (tx_done) begin
                        m_q     <= M_RUN;
                        burst_q <= 1'b0;
                        if (tx_ok) begin
                            gyro_q[0] <= o0;  gyro_q[1] <= o1;  gyro_q[2] <= o2;
                            out_valid_o <= 1'b1;
                            samples_q   <= samples_q + 16'd1;
                            if (acc_off_q != 4'd15) begin
                                acc_q[0] <= rd16(rbuf, {1'b0, acc_off_q},        endian_q);
                                acc_q[1] <= rd16(rbuf, {1'b0, acc_off_q} + 5'd2, endian_q);
                                acc_q[2] <= rd16(rbuf, {1'b0, acc_off_q} + 5'd4, endian_q);
                                acc_valid_o <= 1'b1;
                            end
                            if (tmp_off_q != 4'd15) temp_q <= rd16(rbuf, {1'b0, tmp_off_q}, endian_q);
                        end
                    end
                end

                default: begin                                       // M_ERR: wait for INIT or disable
                    if (!en_q) m_q <= M_OFF;
                    else if (initreq_q) begin
                        initreq_q <= 1'b0;
                        wcnt_q    <= settle_q;
                        m_q       <= M_W1;
                    end
                end
            endcase
        end
    end

    //==========================================================================
    // register read
    //==========================================================================
    wire busy_w = (m_q != M_OFF) && (m_q != M_RUN) && (m_q != M_ERR);
    reg hit;
    always @* begin
        reg_rdata = 32'd0;
        reg_err   = 1'b0;
        hit       = 1'b0;
        case (widx)
            10'd0:  begin reg_rdata = {25'd0, endian_q, cpha_q, cpol_q, bus_q, trtmr_q, 1'b0, en_q}; hit = 1'b1; end
            10'd1:  begin reg_rdata = {27'd0, ovr_q, nackerr_q, iderr_q, initdone_q, busy_w};   hit = 1'b1; end
            10'd2:  begin reg_rdata = {16'd0, i2cdiv_q};      hit = 1'b1; end
            10'd3:  begin reg_rdata = {16'd0, spidiv_q};      hit = 1'b1; end
            10'd4:  begin reg_rdata = {25'd0, addr_q};        hit = 1'b1; end
            10'd5:  begin reg_rdata = {24'd0, expid_q};       hit = 1'b1; end
            10'd6:  begin reg_rdata = {24'd0, whoami_q};      hit = 1'b1; reg_err = reg_pwrite; end
            10'd7:  begin reg_rdata = {24'd0, whoreg_q};      hit = 1'b1; end
            10'd8:  begin reg_rdata = {8'd0, tmr_q};          hit = 1'b1; end
            10'd9:  begin reg_rdata = {8'd0, settle_q};       hit = 1'b1; end
            10'd10: begin reg_rdata = {16'd0, samples_q};     hit = 1'b1; reg_err = reg_pwrite; end
            10'd11: begin reg_rdata = {16'd0, overrun_q};     hit = 1'b1; reg_err = reg_pwrite; end
            10'd12: begin reg_rdata = {16'd0, nacks_q};       hit = 1'b1; reg_err = reg_pwrite; end
            10'd13: begin reg_rdata = {22'd0, (HAS_SPI != 0), (HAS_I2C != 0), VERSION}; hit = 1'b1; reg_err = reg_pwrite; end
            10'd14: begin reg_rdata = {28'd0, initcnt_q};     hit = 1'b1; end
            10'd15: begin reg_rdata = {21'd0, remap_q};       hit = 1'b1; end
            10'd16: begin reg_rdata = {{16{goff_q[0][15]}}, goff_q[0]}; hit = 1'b1; end
            10'd17: begin reg_rdata = {{16{goff_q[1][15]}}, goff_q[1]}; hit = 1'b1; end
            10'd18: begin reg_rdata = {{16{goff_q[2][15]}}, goff_q[2]}; hit = 1'b1; end
            10'd19: begin reg_rdata = {14'd0, dummy_q, wrand_q, rdor_q}; hit = 1'b1; end
            10'd20: begin reg_rdata = {24'd0, burstreg_q};    hit = 1'b1; end
            10'd21: begin reg_rdata = {12'd0, tmp_off_q, acc_off_q, gyro_off_q, 3'd0, blen_q}; hit = 1'b1; end
            10'd22: begin reg_rdata = {16'd0, spirun_q};      hit = 1'b1; end
            10'd56: begin reg_rdata = {{16{temp_q[15]}}, temp_q}; hit = 1'b1; reg_err = reg_pwrite; end
            default: ;
        endcase
        for (j = 0; j < 8; j = j + 1)
            if (widx == (10'd32 + j)) begin reg_rdata = {16'd0, init_q[j]}; hit = 1'b1; end
        for (j = 0; j < 3; j = j + 1) begin
            if (widx == (10'd48 + j)) begin reg_rdata = {{16{gyro_q[j][15]}}, gyro_q[j]}; hit = 1'b1; reg_err = reg_pwrite; end
            if (widx == (10'd52 + j)) begin reg_rdata = {{16{acc_q[j][15]}},  acc_q[j]};  hit = 1'b1; reg_err = reg_pwrite; end
        end
        if (!hit) reg_err = 1'b1;
    end

endmodule