//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_spi_master.v
//  Module      : nexa_spi_master
//  Description : SPI master, byte-command level, with the SAME command interface as
//                nexa_i2c_master so that one transaction engine can drive either:
//                  C_START      assert CS (chip select low)
//                  C_WRITE      shift out wdata_i (the received byte is dropped)
//                  C_READ_ACK / C_READ_NACK  shift out 0xFF and capture rdata_o
//                  C_STOP       release CS
//                A command is accepted when cmd_ready_o = 1; done_o pulses for one
//                clock when it has finished. ack_o is always 1 (SPI has no ACK).
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Timing      : f_sck = f_clk / (2 * (div_i + 1)); div_i >= 2 (MISO is two-flop
//                synchronised, so a half period must be at least 3 clocks). MSB first. cpol_i /
//                cpha_i give the four SPI modes (mode 0: 0/0, mode 3: 1/1). CS is
//                asserted one half period before the first edge and released one half
//                period after the last one. cpol_i / cpha_i / div_i may change only
//                while the master is idle.
//  Notes       : - All pin outputs are registers (glitch-free). MISO is two-flop
//                  synchronised. Idle level of SCK = cpol_i.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_spi_master (
    input  wire         clk,
    input  wire         rst_n,

    input  wire [15:0]  div_i,
    input  wire         cpol_i,
    input  wire         cpha_i,

    input  wire         cmd_valid_i,
    input  wire [2:0]   cmd_i,
    input  wire [7:0]   wdata_i,
    output wire         cmd_ready_o,

    output reg          done_o,
    output reg  [7:0]   rdata_o,
    output wire         ack_o,
    output wire         busy_o,

    output wire         sck_o,
    output wire         mosi_o,
    output wire         cs_n_o,
    input  wire         miso_i
);

    localparam [2:0] C_START = 3'd0, C_WRITE = 3'd1, C_READ_ACK = 3'd2,
                     C_READ_NACK = 3'd3, C_STOP = 3'd4;
    localparam [2:0] ST_IDLE = 3'd0, ST_CSL = 3'd1, ST_XFER = 3'd2, ST_CSH = 3'd3;

    reg [2:0]  st_q;
    reg [4:0]  n_q;
    reg [15:0] dcnt_q;
    reg [7:0]  tx_q, rx_q;
    reg        sck_q, mosi_q, cs_q;
    reg [1:0]  miso_s;
    reg        h_q;

    assign sck_o       = sck_q;
    assign mosi_o      = mosi_q;
    assign cs_n_o      = cs_q;
    assign ack_o       = 1'b1;
    assign cmd_ready_o = (st_q == ST_IDLE);
    assign busy_o      = (st_q != ST_IDLE);

    wire tick = (dcnt_q >= div_i);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) miso_s <= 2'b00;
        else        miso_s <= {miso_s[0], miso_i};
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st_q    <= ST_IDLE;
            n_q     <= 5'd0;
            dcnt_q  <= 16'd0;
            tx_q    <= 8'd0;
            rx_q    <= 8'd0;
            sck_q   <= 1'b0;
            mosi_q  <= 1'b0;
            cs_q    <= 1'b1;
            h_q     <= 1'b0;
            done_o  <= 1'b0;
            rdata_o <= 8'd0;
        end else begin
            done_o <= 1'b0;
            if (st_q == ST_IDLE) begin
                dcnt_q <= 16'd0;
                sck_q  <= cpol_i;
                if (cmd_valid_i) begin
                    h_q <= 1'b0;
                    n_q <= 5'd0;
                    case (cmd_i)
                        C_START: begin st_q <= ST_CSL; cs_q <= 1'b0; end
                        C_WRITE, C_READ_ACK, C_READ_NACK: begin
                            st_q   <= ST_XFER;
                            tx_q   <= (cmd_i == C_WRITE) ? wdata_i : 8'hFF;
                            mosi_q <= (cmd_i == C_WRITE) ? wdata_i[7] : 1'b1;   // ready before the first edge (mode 0)
                        end
                        default: st_q <= ST_CSH;
                    endcase
                end
            end else begin
                if (tick) dcnt_q <= 16'd0;
                else      dcnt_q <= dcnt_q + 16'd1;

                if (tick) begin
                    case (st_q)
                        ST_CSL: begin st_q <= ST_IDLE; done_o <= 1'b1; end      // CS setup time
                        ST_XFER: begin
                            sck_q <= ~sck_q;
                            if (!cpha_i) begin
                                if (!n_q[0]) rx_q <= {rx_q[6:0], miso_s[1]};     // leading edge: sample
                                else begin                                       // trailing edge: next bit
                                    tx_q   <= {tx_q[6:0], 1'b0};
                                    mosi_q <= tx_q[6];
                                end
                            end else begin
                                if (!n_q[0]) begin                               // leading edge: new bit
                                    mosi_q <= tx_q[7];
                                    tx_q   <= {tx_q[6:0], 1'b0};
                                end else rx_q <= {rx_q[6:0], miso_s[1]};         // trailing edge: sample
                            end
                            if (n_q == 5'd15) begin
                                st_q    <= ST_IDLE;
                                done_o  <= 1'b1;
                                rdata_o <= cpha_i ? {rx_q[6:0], miso_s[1]} : rx_q;
                            end else n_q <= n_q + 5'd1;
                        end
                        default: begin                                          // ST_CSH
                            if (!h_q) begin cs_q <= 1'b1; h_q <= 1'b1; end      // CS hold time, then release
                            else begin st_q <= ST_IDLE; done_o <= 1'b1; end
                        end
                    endcase
                end
            end
        end
    end

endmodule