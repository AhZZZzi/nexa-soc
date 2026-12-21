// Formal wrapper: nexa_apb_uart (FIFO depth 4) with a FREE, protocol-legal APB
// master and free pins. The invariants are inside the RTL under `ifdef FORMAL.
`timescale 1ns/1ps
module f_top (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        psel,
    input  wire        penable,
    input  wire        pwrite,
    input  wire [11:0] paddr,
    input  wire [31:0] pwdata,
    input  wire [3:0]  pstrb,
    input  wire        rxd_i,
    input  wire        cts_n_i
);
    wire [31:0] prdata; wire pready, pslverr, txd, rts_n, irq, dma_rx, dma_tx;
    nexa_apb_uart #(.FIFO_ADDR_W(2), .DIV_W(8), .DIV_RESET(2), .FRAC_RESET(0)) dut (
        .clk(clk), .rst_n(rst_n), .psel(psel), .penable(penable), .pwrite(pwrite),
        .paddr(paddr), .pwdata(pwdata), .pstrb(pstrb),
        .prdata(prdata), .pready(pready), .pslverr(pslverr),
        .rxd_i(rxd_i), .txd_o(txd), .cts_n_i(cts_n_i), .rts_n_o(rts_n),
        .irq_o(irq), .dma_rx_req_o(dma_rx), .dma_tx_req_o(dma_tx));

    reg first = 1'b1;
    always @(posedge clk) first <= 1'b0;
    always @* assume (rst_n == !first);

    // APB protocol: SETUP (psel, !penable) is followed by ACCESS (psel, penable)
    // with the same controls; PENABLE never without PSEL.
    reg psel_q, pen_q, pw_q; reg [11:0] pa_q; reg [31:0] pd_q; reg [3:0] ps_q;
    always @(posedge clk) begin psel_q <= psel; pen_q <= penable; pw_q <= pwrite; pa_q <= paddr; pd_q <= pwdata; ps_q <= pstrb; end
    wire in_setup  = !first && psel_q && !pen_q;
    wire in_access = !first && psel_q && pen_q;
    always @* begin
        assume (!penable || psel);
        assume (!in_setup  || (psel && penable && pwrite == pw_q && paddr == pa_q && pwdata == pd_q && pstrb == ps_q));
        assume (!in_access || !penable);
        assume (first || psel_q || !penable);
    end
endmodule
