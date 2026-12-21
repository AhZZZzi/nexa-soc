//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_imu_txn.v
//  Module      : nexa_imu_txn
//  Description : Register-transaction engine of the IMU interface. Turns "read len
//                registers starting at R" and "write V to register R" into the byte
//                commands of an I2C or an SPI master (both masters share the same
//                command encoding, so only the step table differs):
//                  I2C read : START, W addr+W, W reg, START, W addr+R, READ x len, STOP
//                  I2C write: START, W addr+W, W reg, W val, STOP
//                  SPI read : CS, W (reg | RD_OR), dummy x D, READ x len, CS off
//                  SPI write: CS, W (reg & WR_AND), W val, CS off
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Notes       : - go_i (1-clock pulse, when busy_o = 0) with kind_i (0 read, 1 write),
//                  reg_i, val_i, len_i (1..16). done_o pulses once when the transaction
//                  is over; ok_o tells whether it worked. rbuf_o holds the bytes read
//                  (byte i in bits [8*i +: 8]).
//                - I2C only: a slave that does not acknowledge aborts the transaction
//                  with a STOP, ok_o = 0 and nack_o pulses once.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_imu_txn (
    input  wire         clk,
    input  wire         rst_n,

    input  wire         bus_spi_i,        // 0 = I2C, 1 = SPI
    input  wire [6:0]   addr_i,           // I2C device address
    input  wire [7:0]   rd_or_i,          // SPI: ORed on the register address for a read
    input  wire [7:0]   wr_and_i,         // SPI: ANDed on the register address for a write
    input  wire [1:0]   dummy_i,          // SPI: dummy bytes after the address of a read

    input  wire         go_i,
    input  wire         kind_i,
    input  wire [7:0]   reg_i,
    input  wire [7:0]   val_i,
    input  wire [4:0]   len_i,

    output wire         busy_o,
    output reg          done_o,
    output reg          ok_o,
    output reg          nack_o,
    output wire [127:0] rbuf_o,

    // master command port
    output wire         m_valid_o,
    output reg  [2:0]   m_cmd_o,
    output reg  [7:0]   m_wdata_o,
    input  wire         m_ready_i,
    input  wire         m_done_i,
    input  wire [7:0]   m_rdata_i,
    input  wire         m_ack_i
);

    localparam [2:0] C_START = 3'd0, C_WRITE = 3'd1, C_READ_ACK = 3'd2,
                     C_READ_NACK = 3'd3, C_STOP = 3'd4;
    localparam [1:0] T_IDLE = 2'd0, T_ISSUE = 2'd1, T_WAIT = 2'd2;

    reg [1:0]   t_q;
    reg [3:0]   step_q;
    reg [4:0]   ri_q;
    reg [1:0]   di_q;
    reg         abort_q;
    reg         kind_q, spi_q;
    reg [7:0]   reg_q, val_q;
    reg [4:0]   len_q;
    reg [2:0]   last_cmd_q;
    reg [127:0] rbuf_q;

    assign busy_o    = (t_q != T_IDLE);
    assign rbuf_o    = rbuf_q;
    assign m_valid_o = (t_q == T_ISSUE);

    wire last_rd = (ri_q == len_q - 5'd1);

    // step that releases the bus
    reg [3:0] stop_step;
    always @* begin
        case ({spi_q, kind_q})
            2'b00:   stop_step = 4'd6;     // I2C read
            2'b01:   stop_step = 4'd4;     // I2C write
            2'b10:   stop_step = 4'd4;     // SPI read
            default: stop_step = 4'd3;     // SPI write
        endcase
    end

    // command of the current step
    always @* begin
        m_cmd_o   = C_STOP;
        m_wdata_o = 8'd0;
        case ({spi_q, kind_q})
            2'b00: begin                                   // I2C read
                case (step_q)
                    4'd0: m_cmd_o = C_START;
                    4'd1: begin m_cmd_o = C_WRITE; m_wdata_o = {addr_i, 1'b0}; end
                    4'd2: begin m_cmd_o = C_WRITE; m_wdata_o = reg_q; end
                    4'd3: m_cmd_o = C_START;
                    4'd4: begin m_cmd_o = C_WRITE; m_wdata_o = {addr_i, 1'b1}; end
                    4'd5: m_cmd_o = last_rd ? C_READ_NACK : C_READ_ACK;
                    default: m_cmd_o = C_STOP;
                endcase
            end
            2'b01: begin                                   // I2C write
                case (step_q)
                    4'd0: m_cmd_o = C_START;
                    4'd1: begin m_cmd_o = C_WRITE; m_wdata_o = {addr_i, 1'b0}; end
                    4'd2: begin m_cmd_o = C_WRITE; m_wdata_o = reg_q; end
                    4'd3: begin m_cmd_o = C_WRITE; m_wdata_o = val_q; end
                    default: m_cmd_o = C_STOP;
                endcase
            end
            2'b10: begin                                   // SPI read
                case (step_q)
                    4'd0: m_cmd_o = C_START;
                    4'd1: begin m_cmd_o = C_WRITE; m_wdata_o = reg_q | rd_or_i; end
                    4'd2: m_cmd_o = C_READ_ACK;            // dummy byte
                    4'd3: m_cmd_o = last_rd ? C_READ_NACK : C_READ_ACK;
                    default: m_cmd_o = C_STOP;
                endcase
            end
            default: begin                                 // SPI write
                case (step_q)
                    4'd0: m_cmd_o = C_START;
                    4'd1: begin m_cmd_o = C_WRITE; m_wdata_o = reg_q & wr_and_i; end
                    4'd2: begin m_cmd_o = C_WRITE; m_wdata_o = val_q; end
                    default: m_cmd_o = C_STOP;
                endcase
            end
        endcase
    end

    wire is_read_step = ((m_cmd_o == C_READ_ACK) || (m_cmd_o == C_READ_NACK)) &&
                        !(spi_q && !kind_q && step_q == 4'd2);          // not the SPI dummy byte
    wire is_dummy     = spi_q && !kind_q && (step_q == 4'd2);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            t_q        <= T_IDLE;
            step_q     <= 4'd0;
            ri_q       <= 5'd0;
            di_q       <= 2'd0;
            abort_q    <= 1'b0;
            kind_q     <= 1'b0;
            spi_q      <= 1'b0;
            reg_q      <= 8'd0;
            val_q      <= 8'd0;
            len_q      <= 5'd1;
            last_cmd_q <= C_STOP;
            rbuf_q     <= 128'd0;
            done_o     <= 1'b0;
            ok_o       <= 1'b0;
            nack_o     <= 1'b0;
        end else begin
            done_o <= 1'b0;
            nack_o <= 1'b0;
            case (t_q)
                T_IDLE: begin
                    if (go_i) begin
                        kind_q  <= kind_i;
                        spi_q   <= bus_spi_i;
                        reg_q   <= reg_i;
                        val_q   <= val_i;
                        len_q   <= (len_i == 5'd0) ? 5'd1 : len_i;
                        step_q  <= 4'd0;
                        ri_q    <= 5'd0;
                        di_q    <= 2'd0;
                        abort_q <= 1'b0;
                        t_q     <= T_ISSUE;
                    end
                end

                T_ISSUE: begin
                    if (m_ready_i) begin
                        last_cmd_q <= m_cmd_o;
                        t_q        <= T_WAIT;
                    end
                end

                T_WAIT: begin
                    if (m_done_i) begin
                        t_q <= T_ISSUE;
                        if (last_cmd_q == C_STOP) begin
                            t_q    <= T_IDLE;
                            done_o <= 1'b1;
                            ok_o   <= ~abort_q;
                        end else if (last_cmd_q == C_WRITE && !m_ack_i) begin
                            abort_q <= 1'b1;
                            nack_o  <= 1'b1;
                            step_q  <= stop_step;
                        end else if (is_dummy) begin
                            if (di_q + 2'd1 >= dummy_i) step_q <= 4'd3;
                            else                        di_q   <= di_q + 2'd1;
                        end else if (is_read_step) begin
                            rbuf_q[ri_q*8 +: 8] <= m_rdata_i;
                            if (last_rd) step_q <= stop_step;
                            else         ri_q   <= ri_q + 5'd1;
                        end else if (spi_q && !kind_q && step_q == 4'd1) begin
                            step_q <= (dummy_i == 2'd0) ? 4'd3 : 4'd2;     // SPI read: skip the dummy bytes
                        end else begin
                            step_q <= step_q + 4'd1;
                        end
                    end
                end

                default: t_q <= T_IDLE;
            endcase
        end
    end

endmodule