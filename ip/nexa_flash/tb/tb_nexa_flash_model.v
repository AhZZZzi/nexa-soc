//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : tb_nexa_flash_model.v
//  Module      : tb_nexa_flash_model
//  Description : Behavioural W25Q-style SPI NOR Flash model for simulation
//                (Mode 0 CPOL=0/CPHA=0 and Mode 3 CPOL=1/CPHA=1).
//                Supports: 0x9F RDID, 0x05 RDSR, 0x06 WREN, 0x04 WRDI,
//                0x03 READ, 0x0B FAST_READ, 0x02 PAGE_PROGRAM, 0x20 SECTOR_ERASE.
//  Version     : 1.0
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_nexa_flash_model #(
    parameter MEM_BYTES  = 4096,
    parameter [23:0] JEDEC_ID = 24'hEF4016
) (
    input  wire cs_n_i,
    input  wire sck_i,
    input  wire mosi_i,
    output reg  miso_o
);

    localparam [7:0] CMD_WRDI  = 8'h04,
                     CMD_RDSR  = 8'h05,
                     CMD_WREN  = 8'h06,
                     CMD_READ  = 8'h03,
                     CMD_FREAD = 8'h0B,
                     CMD_PP    = 8'h02,
                     CMD_SE    = 8'h20,
                     CMD_RDID  = 8'h9F;

    reg [7:0]  mem [0:MEM_BYTES-1];
    reg        wel_q;

    reg [2:0]  bit_cnt_q;
    reg [7:0]  rx_shift_q;
    reg [7:0]  tx_shift_q;
    reg [7:0]  cmd_q;
    reg [23:0] addr_q;
    reg [15:0] byte_idx_q;

    integer k;
    initial begin
        wel_q      = 1'b0;
        bit_cnt_q  = 3'd0;
        rx_shift_q = 8'd0;
        tx_shift_q = 8'hFF;
        cmd_q      = 8'd0;
        addr_q     = 24'd0;
        byte_idx_q = 16'd0;
        miso_o     = 1'b1;
        for (k = 0; k < MEM_BYTES; k = k + 1)
            mem[k] = 8'hFF;
        // Pre-seed recognizable signature at 0x000..0x003
        mem[0] = 8'h4E; // 'N'
        mem[1] = 8'h45; // 'E'
        mem[2] = 8'h58; // 'X'
        mem[3] = 8'h41; // 'A'
    end

    wire [7:0] rx_byte_w = {rx_shift_q[6:0], mosi_i};

    function [7:0] rdid_byte;
        input [15:0] bidx;
        begin
            case (bidx)
                16'd0:   rdid_byte = JEDEC_ID[23:16];
                16'd1:   rdid_byte = JEDEC_ID[15:8];
                16'd2:   rdid_byte = JEDEC_ID[7:0];
                default: rdid_byte = 8'hFF;
            endcase
        end
    endfunction

    wire [11:0] addr_masked = addr_q[11:0];

    always @(posedge cs_n_i) begin
        if ((cmd_q == CMD_PP || cmd_q == CMD_SE) && wel_q) begin
            if (cmd_q == CMD_SE && byte_idx_q >= 16'd4) begin : blk_erase
                integer sbase, e;
                sbase = {addr_q[11:8], 8'h00}; // 256B test sector granularity within 4KB model
                for (e = 0; e < 256; e = e + 1)
                    mem[(sbase + e) % MEM_BYTES] <= 8'hFF;
            end
            wel_q <= 1'b0;
        end
        bit_cnt_q  <= 3'd0;
        byte_idx_q <= 16'd0;
        cmd_q      <= 8'd0;
        tx_shift_q <= 8'hFF;
        miso_o     <= 1'b1;
    end

    always @(posedge sck_i) begin
        if (!cs_n_i) begin
            rx_shift_q <= rx_byte_w;
            if (bit_cnt_q != 3'd7) begin
                bit_cnt_q <= bit_cnt_q + 3'd1;
            end else begin
                bit_cnt_q  <= 3'd0;
                byte_idx_q <= byte_idx_q + 16'd1;

                if (byte_idx_q == 16'd0) begin
                    cmd_q <= rx_byte_w;
                    case (rx_byte_w)
                        CMD_WREN: begin
                            wel_q      <= 1'b1;
                            tx_shift_q <= 8'hFF;
                        end
                        CMD_WRDI: begin
                            wel_q      <= 1'b0;
                            tx_shift_q <= 8'hFF;
                        end
                        CMD_RDSR: begin
                            tx_shift_q <= {6'd0, wel_q, 1'b0};
                        end
                        CMD_RDID: begin
                            tx_shift_q <= rdid_byte(16'd0);
                        end
                        default: begin
                            tx_shift_q <= 8'hFF;
                        end
                    endcase
                end else if (byte_idx_q <= 16'd3) begin
                    case (cmd_q)
                        CMD_RDSR: tx_shift_q <= {6'd0, wel_q, 1'b0};
                        CMD_RDID: tx_shift_q <= rdid_byte(byte_idx_q);
                        CMD_READ, CMD_FREAD, CMD_PP, CMD_SE: begin
                            addr_q <= {addr_q[15:0], rx_byte_w};
                            if (cmd_q == CMD_READ && byte_idx_q == 16'd3) begin
                                tx_shift_q <= mem[{addr_q[3:0], rx_byte_w} % MEM_BYTES];
                            end else begin
                                tx_shift_q <= 8'hFF;
                            end
                        end
                        default: tx_shift_q <= 8'hFF;
                    endcase
                end else begin
                    case (cmd_q)
                        CMD_READ: begin
                            addr_q     <= addr_q + 24'd1;
                            tx_shift_q <= mem[(addr_masked + 12'd1) % MEM_BYTES];
                        end
                        CMD_FREAD: begin
                            if (byte_idx_q == 16'd4) begin
                                // End of dummy byte: preload byte at addr_q
                                tx_shift_q <= mem[addr_masked % MEM_BYTES];
                            end else begin
                                addr_q     <= addr_q + 24'd1;
                                tx_shift_q <= mem[(addr_masked + 12'd1) % MEM_BYTES];
                            end
                        end
                        CMD_PP: begin
                            if (wel_q) begin
                                mem[addr_masked % MEM_BYTES] <= mem[addr_masked % MEM_BYTES] & rx_byte_w;
                                addr_q[7:0] <= addr_q[7:0] + 8'd1;
                            end
                            tx_shift_q <= 8'hFF;
                        end
                        CMD_RDID: tx_shift_q <= rdid_byte(byte_idx_q);
                        CMD_RDSR: tx_shift_q <= {6'd0, wel_q, 1'b0};
                        default:  tx_shift_q <= 8'hFF;
                    endcase
                end
            end
        end
    end

    always @(negedge sck_i) begin
        if (!cs_n_i) begin
            miso_o     <= tx_shift_q[7];
            tx_shift_q <= {tx_shift_q[6:0], 1'b1};
        end
    end

endmodule
