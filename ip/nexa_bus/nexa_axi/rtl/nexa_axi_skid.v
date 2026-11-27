//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_axi_skid.v
//  Module      : nexa_axi_skid
//  Description : Full-throughput valid/ready register slice (skid buffer)
//                for one AXI channel.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.0
//  Notes       : s_ready, m_valid and m_data all come straight from flops.
//                Data flops have no reset. BYPASS=1 makes it a plain wire.
//------------------------------------------------------------------------------
`timescale 1ns/1ps
module nexa_axi_skid #(
    parameter W      = 32,
    parameter BYPASS = 0
) (
    input  wire         clk,
    input  wire         rst_n,

    input  wire         s_valid,
    output wire         s_ready,
    input  wire [W-1:0] s_data,

    output wire         m_valid,
    input  wire         m_ready,
    output wire [W-1:0] m_data
);

generate
if (BYPASS != 0) begin : g_bypass

    assign m_valid = s_valid;
    assign s_ready = m_ready;
    assign m_data  = s_data;

end else begin : g_slice

    reg         m_valid_q;
    reg [W-1:0] m_data_q;
    reg         skid_valid_q;
    reg [W-1:0] skid_data_q;

    assign s_ready = ~skid_valid_q;
    assign m_valid = m_valid_q;
    assign m_data  = m_data_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            m_valid_q    <= 1'b0;
            skid_valid_q <= 1'b0;
        end else begin
            if (skid_valid_q) begin
                if (m_ready) skid_valid_q <= 1'b0;
            end else if (s_valid) begin
                if (!m_valid_q || m_ready) m_valid_q    <= 1'b1;
                else                       skid_valid_q <= 1'b1;
            end else if (m_ready) begin
                m_valid_q <= 1'b0;
            end
        end
    end

    always @(posedge clk) begin
        if (skid_valid_q) begin
            if (m_ready) m_data_q <= skid_data_q;
        end else if (s_valid && (!m_valid_q || m_ready)) begin
            m_data_q <= s_data;
        end

        if (!skid_valid_q && s_valid && m_valid_q && !m_ready)
            skid_data_q <= s_data;
    end

end
endgenerate

endmodule
