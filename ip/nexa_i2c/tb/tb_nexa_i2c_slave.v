//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_i2c_slave.v
//  Module      : tb_nexa_i2c_slave
//  Description : Behavioural open-drain I2C slave model (256-byte register
//                file with auto-increment pointer, repeated START, clock
//                stretching, and optional NACK injection) for simulation only.
//  Clock/Reset : clk / rst_n
//  Version     : 1.0
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_i2c_slave #(
    parameter [6:0] DEV_ADDR = 7'h76
) (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        scl_i,
    input  wire        sda_i,
    output reg         scl_oe_o,
    output reg         sda_oe_o,

    input  wire [15:0] stretch_cycles_i,
    input  wire        nack_data_i
);

    localparam [3:0] SL_IDLE         = 4'd0,
                     SL_ADDR         = 4'd1,
                     SL_ADDR_ACK_F   = 4'd2,
                     SL_ADDR_ACK_R   = 4'd3,
                     SL_ADDR_ACK_H   = 4'd4,
                     SL_WR_DATA      = 4'd5,
                     SL_WR_ACK_F     = 4'd6,
                     SL_WR_ACK_R     = 4'd7,
                     SL_WR_ACK_H     = 4'd8,
                     SL_RD_DATA      = 4'd9,
                     SL_RD_DATA_F    = 4'd10,
                     SL_RD_ACK       = 4'd11,
                     SL_RD_ACK_F     = 4'd12,
                     SL_IGNORE       = 4'd13;

    reg [7:0]  regs [0:255];
    reg [3:0]  st_q;
    reg [2:0]  bit_q;
    reg [7:0]  sh_q, tx_q, reg_ptr_q;
    reg        rw_q, wr_ptr_done_q, m_ack_q;
    reg        scl_d, sda_d;
    reg [15:0] stretch_q;

    integer k;
    initial begin
        for (k = 0; k < 256; k = k + 1) regs[k] = 8'hA0 ^ k[7:0];
        regs[8'hD0] = 8'h58;    // BMP280-style chip ID for sensor-like tests
    end

    wire start_cond =  scl_i &&  scl_d && !sda_i &&  sda_d;
    wire stop_cond  =  scl_i &&  scl_d &&  sda_i && !sda_d;
    wire scl_rise   =  scl_i && !scl_d;
    wire scl_fall   = !scl_i &&  scl_d;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st_q          <= SL_IDLE;
            bit_q         <= 3'd0;
            sh_q          <= 8'd0;
            tx_q          <= 8'd0;
            reg_ptr_q     <= 8'd0;
            rw_q          <= 1'b0;
            wr_ptr_done_q <= 1'b0;
            m_ack_q       <= 1'b0;
            scl_d         <= 1'b1;
            sda_d         <= 1'b1;
            scl_oe_o      <= 1'b0;
            sda_oe_o      <= 1'b0;
            stretch_q     <= 16'd0;
        end else begin
            scl_d <= scl_i;
            sda_d <= sda_i;

            if (stretch_q != 16'd0) begin
                stretch_q <= stretch_q - 16'd1;
                if (stretch_q == 16'd1) scl_oe_o <= 1'b0;
            end else if (start_cond) begin
                st_q          <= SL_ADDR;
                bit_q         <= 3'd0;
                wr_ptr_done_q <= 1'b0;
                sda_oe_o      <= 1'b0;
                scl_oe_o      <= 1'b0;
            end else if (stop_cond) begin
                st_q     <= SL_IDLE;
                sda_oe_o <= 1'b0;
                scl_oe_o <= 1'b0;
            end else begin
                case (st_q)
                    SL_IDLE: begin
                        sda_oe_o <= 1'b0;
                        scl_oe_o <= 1'b0;
                    end

                    SL_ADDR: begin
                        if (scl_rise) begin
                            sh_q <= {sh_q[6:0], sda_i};
                            if (bit_q == 3'd7) begin
                                rw_q <= sda_i;
                                st_q <= SL_ADDR_ACK_F;
                            end else begin
                                bit_q <= bit_q + 3'd1;
                            end
                        end
                    end

                    SL_ADDR_ACK_F: begin
                        if (scl_fall) begin
                            if (sh_q[7:1] == DEV_ADDR) begin
                                sda_oe_o <= 1'b1;
                                if (stretch_cycles_i != 16'd0) begin
                                    scl_oe_o  <= 1'b1;
                                    stretch_q <= stretch_cycles_i;
                                end
                                st_q <= SL_ADDR_ACK_R;
                            end else begin
                                sda_oe_o <= 1'b0;
                                st_q     <= SL_IGNORE;
                            end
                        end
                    end

                    SL_ADDR_ACK_R: begin
                        if (scl_rise) st_q <= SL_ADDR_ACK_H;
                    end

                    SL_ADDR_ACK_H: begin
                        if (scl_fall) begin
                            bit_q <= 3'd0;
                            if (rw_q) begin
                                tx_q     <= regs[reg_ptr_q];
                                sda_oe_o <= ~regs[reg_ptr_q][7];
                                st_q     <= SL_RD_DATA;
                            end else begin
                                sda_oe_o <= 1'b0;
                                st_q     <= SL_WR_DATA;
                            end
                        end
                    end

                    SL_WR_DATA: begin
                        if (scl_rise) begin
                            sh_q <= {sh_q[6:0], sda_i};
                            if (bit_q == 3'd7) st_q <= SL_WR_ACK_F;
                            else               bit_q <= bit_q + 3'd1;
                        end
                    end

                    SL_WR_ACK_F: begin
                        if (scl_fall) begin
                            if (nack_data_i) begin
                                sda_oe_o <= 1'b0;
                            end else begin
                                sda_oe_o <= 1'b1;
                                if (!wr_ptr_done_q) begin
                                    reg_ptr_q     <= sh_q;
                                    wr_ptr_done_q <= 1'b1;
                                end else begin
                                    regs[reg_ptr_q] <= sh_q;
                                    reg_ptr_q       <= reg_ptr_q + 8'd1;
                                end
                            end
                            st_q <= SL_WR_ACK_R;
                        end
                    end

                    SL_WR_ACK_R: begin
                        if (scl_rise) st_q <= SL_WR_ACK_H;
                    end

                    SL_WR_ACK_H: begin
                        if (scl_fall) begin
                            sda_oe_o <= 1'b0;
                            bit_q    <= 3'd0;
                            st_q     <= SL_WR_DATA;
                        end
                    end

                    SL_RD_DATA: begin
                        if (scl_rise) st_q <= SL_RD_DATA_F;
                    end

                    SL_RD_DATA_F: begin
                        if (scl_fall) begin
                            if (bit_q == 3'd7) begin
                                sda_oe_o <= 1'b0;
                                reg_ptr_q <= reg_ptr_q + 8'd1;
                                st_q     <= SL_RD_ACK;
                            end else begin
                                bit_q    <= bit_q + 3'd1;
                                tx_q     <= {tx_q[6:0], 1'b0};
                                sda_oe_o <= ~tx_q[6];
                                st_q     <= SL_RD_DATA;
                            end
                        end
                    end

                    SL_RD_ACK: begin
                        if (scl_rise) begin
                            m_ack_q <= ~sda_i;
                            st_q    <= SL_RD_ACK_F;
                        end
                    end

                    SL_RD_ACK_F: begin
                        if (scl_fall) begin
                            if (m_ack_q) begin
                                tx_q     <= regs[reg_ptr_q];
                                sda_oe_o <= ~regs[reg_ptr_q][7];
                                bit_q    <= 3'd0;
                                st_q     <= SL_RD_DATA;
                            end else begin
                                sda_oe_o <= 1'b0;
                                st_q     <= SL_IGNORE;
                            end
                        end
                    end

                    default: sda_oe_o <= 1'b0;
                endcase
            end
        end
    end

endmodule
