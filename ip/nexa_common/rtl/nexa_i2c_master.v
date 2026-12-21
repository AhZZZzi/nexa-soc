//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_i2c_master.v
//  Module      : nexa_i2c_master
//  Description : I2C master, byte-command level. One command at a time:
//                  C_START      (start or repeated start)
//                  C_WRITE      send wdata_i, then read the slave ACK -> ack_o
//                  C_READ_ACK   receive a byte (answer with ACK, more bytes follow)
//                  C_READ_NACK  receive a byte (answer with NACK, last byte)
//                  C_STOP
//                A command is accepted when cmd_ready_o = 1; done_o pulses for one
//                clock when it has finished (rdata_o / ack_o are valid then).
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Pins        : open-drain model: scl_oe_o / sda_oe_o = 1 pulls the line LOW,
//                0 releases it (the pad or the external pull-up makes it high).
//                scl_i / sda_i are the line levels (two-flop synchronised here).
//                No tri-state inside the RTL, so it maps on any IO cell.
//  Timing      : every bit is four quarter periods of (div_i + 1) clocks, so
//                f_scl = f_clk / (4 * (div_i + 1)). 50 MHz, 400 kHz: div_i = 31
//                (390 kHz). div_i must be at least 3. Clock stretching by the slave
//                is honoured (the master waits for SCL to rise).
//  Notes       : - Single master only: no arbitration.
//                - After C_WRITE, ack_o = 1 means the slave acknowledged.
//                - Outputs of the pin drivers are registers (glitch-free).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_i2c_master (
    input  wire         clk,
    input  wire         rst_n,

    input  wire [15:0]  div_i,

    input  wire         cmd_valid_i,
    input  wire [2:0]   cmd_i,
    input  wire [7:0]   wdata_i,
    output wire         cmd_ready_o,

    output reg          done_o,
    output reg  [7:0]   rdata_o,
    output reg          ack_o,
    output wire         busy_o,

    output wire         scl_oe_o,
    output wire         sda_oe_o,
    input  wire         scl_i,
    input  wire         sda_i
);

    localparam [2:0] C_START = 3'd0, C_WRITE = 3'd1, C_READ_ACK = 3'd2,
                     C_READ_NACK = 3'd3, C_STOP = 3'd4;
    localparam [2:0] ST_IDLE = 3'd0, ST_START = 3'd1, ST_WR = 3'd2, ST_RD = 3'd3, ST_STOP = 3'd4;

    reg [2:0]  st_q;
    reg [1:0]  ph_q;
    reg [3:0]  bit_q;
    reg [15:0] dcnt_q;
    reg [7:0]  sh_q;
    reg        ack_send_q;                       // 1 = answer a read with ACK
    reg        scl_oe_q, sda_oe_q;
    reg [1:0]  scl_s, sda_s;

    assign scl_oe_o    = scl_oe_q;
    assign sda_oe_o    = sda_oe_q;
    assign cmd_ready_o = (st_q == ST_IDLE);
    assign busy_o      = (st_q != ST_IDLE);

    wire scl_hi = scl_s[1];
    wire sda_v  = sda_s[1];
    wire tick   = (dcnt_q >= div_i);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            scl_s <= 2'b11;
            sda_s <= 2'b11;
        end else begin
            scl_s <= {scl_s[0], scl_i};
            sda_s <= {sda_s[0], sda_i};
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st_q       <= ST_IDLE;
            ph_q       <= 2'd0;
            bit_q      <= 4'd0;
            dcnt_q     <= 16'd0;
            sh_q       <= 8'd0;
            ack_send_q <= 1'b0;
            scl_oe_q   <= 1'b0;
            sda_oe_q   <= 1'b0;
            done_o     <= 1'b0;
            rdata_o    <= 8'd0;
            ack_o      <= 1'b0;
        end else begin
            done_o <= 1'b0;

            if (st_q == ST_IDLE) begin
                dcnt_q <= 16'd0;
                if (cmd_valid_i) begin
                    ph_q  <= 2'd0;
                    bit_q <= 4'd0;
                    sh_q  <= wdata_i;
                    case (cmd_i)
                        C_START:     st_q <= ST_START;
                        C_WRITE:     st_q <= ST_WR;
                        C_READ_ACK:  begin st_q <= ST_RD; ack_send_q <= 1'b1; end
                        C_READ_NACK: begin st_q <= ST_RD; ack_send_q <= 1'b0; end
                        default:     st_q <= ST_STOP;
                    endcase
                end
            end else begin
                if (tick) dcnt_q <= 16'd0;
                else      dcnt_q <= dcnt_q + 16'd1;

                if (tick) begin
                    case (st_q)
                        //----------------------------------------------------
                        ST_START: begin
                            case (ph_q)
                                2'd0: begin sda_oe_q <= 1'b0; ph_q <= 2'd1; end
                                2'd1: begin scl_oe_q <= 1'b0; ph_q <= 2'd2; end
                                2'd2: if (scl_hi) begin sda_oe_q <= 1'b1; ph_q <= 2'd3; end    // waits while the slave stretches
                                default: begin scl_oe_q <= 1'b1; st_q <= ST_IDLE; done_o <= 1'b1; end
                            endcase
                        end
                        //----------------------------------------------------
                        ST_WR: begin
                            case (ph_q)
                                2'd0: begin
                                    sda_oe_q <= (bit_q < 4'd8) ? ~sh_q[7] : 1'b0;   // bit 8 = ACK slot
                                    ph_q <= 2'd1;
                                end
                                2'd1: begin scl_oe_q <= 1'b0; ph_q <= 2'd2; end
                                2'd2: if (scl_hi) begin
                                    if (bit_q == 4'd8) ack_o <= ~sda_v;
                                    ph_q <= 2'd3;
                                end
                                default: begin
                                    scl_oe_q <= 1'b1;
                                    ph_q     <= 2'd0;
                                    if (bit_q == 4'd8) begin st_q <= ST_IDLE; done_o <= 1'b1; end
                                    else begin sh_q <= {sh_q[6:0], 1'b0}; bit_q <= bit_q + 4'd1; end
                                end
                            endcase
                        end
                        //----------------------------------------------------
                        ST_RD: begin
                            case (ph_q)
                                2'd0: begin
                                    sda_oe_q <= (bit_q < 4'd8) ? 1'b0 : ack_send_q;  // ACK = drive low
                                    ph_q <= 2'd1;
                                end
                                2'd1: begin scl_oe_q <= 1'b0; ph_q <= 2'd2; end
                                2'd2: if (scl_hi) begin
                                    if (bit_q < 4'd8) sh_q <= {sh_q[6:0], sda_v};
                                    ph_q <= 2'd3;
                                end
                                default: begin
                                    scl_oe_q <= 1'b1;
                                    ph_q     <= 2'd0;
                                    if (bit_q == 4'd8) begin
                                        rdata_o <= sh_q;
                                        st_q    <= ST_IDLE;
                                        done_o  <= 1'b1;
                                    end else bit_q <= bit_q + 4'd1;
                                end
                            endcase
                        end
                        //----------------------------------------------------
                        default: begin                                           // ST_STOP
                            case (ph_q)
                                2'd0: begin sda_oe_q <= 1'b1; ph_q <= 2'd1; end
                                2'd1: begin scl_oe_q <= 1'b0; ph_q <= 2'd2; end
                                2'd2: if (scl_hi) begin sda_oe_q <= 1'b0; ph_q <= 2'd3; end
                                default: begin st_q <= ST_IDLE; done_o <= 1'b1; end
                            endcase
                        end
                    endcase
                end
            end
        end
    end

endmodule