//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_adc_slot.v
//  Module      : nexa_adc_slot
//  Description : Plug-in wrapper that puts nexa_apb_adc on ONE slot of the
//                32-slot APB bus. Takes the bus exactly as the SoC exports it
//                (one-hot PSEL vector, shared PADDR/PWDATA/...) and returns
//                PREADY / PSLVERR / PRDATA vectors with the slot's response
//                already placed at bit SLOT, zeros elsewhere.
//  Clock/Reset : clk / rst_n (async assert, active-low)
//  Version     : 1.4
//  Notes       : Integration = 1 instance + OR the three vectors into the
//                existing ext_pready / ext_pslverr / ext_prdata of the board
//                top (the same place nexa_apb_dbgio is hooked). No original
//                file is touched by this module.
//                  .apb_psel_i   (apb_psel)           <- from nexa_soc_min
//                  .apb_paddr_i  (apb_paddr[11:0])
//                  ext_pslverr = dbg_pslverr_vec | adc_pslverr_vec;
//                  ext_prdata  = dbg_prdata_vec  | adc_prdata_vec;
//                SLOT must also be set in NEXA_APB_SLOT_EN (one line) when the
//                block is merged, otherwise the mux prunes the slot.
//                No logic of its own: only wiring and shifts -> no cells.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_adc_slot #(
    parameter NUM_SLOTS = 32,
    parameter SLOT      = 22,          // NEXA_APB_ADC
    parameter NUM_CH    = 4,
    parameter RES       = 12,
    parameter FIFO_AW   = 3,
    parameter HAS_FIFO  = 1,
    parameter CMP_SYNC  = 1,
    parameter NUM_TRIG  = 1,
    parameter OVS_MAX   = 0,
    parameter HAS_TEST  = 1,
    parameter RES_PIPE  = 0
) (
    input  wire                     clk,
    input  wire                     rst_n,

    // APB bus as exported by the SoC (slave side)
    input  wire [NUM_SLOTS-1:0]     apb_psel_i,
    input  wire                     apb_penable_i,
    input  wire                     apb_pwrite_i,
    input  wire [11:0]              apb_paddr_i,
    input  wire [31:0]              apb_pwdata_i,
    input  wire [3:0]               apb_pstrb_i,

    // responses, already positioned at bit/slot SLOT (OR them with the others)
    output wire [NUM_SLOTS-1:0]     apb_pready_o,
    output wire [NUM_SLOTS-1:0]     apb_pslverr_o,
    output wire [NUM_SLOTS*32-1:0]  apb_prdata_o,

    // analog macro boundary
    output wire                     adc_pd_o,
    output wire                     adc_smp_o,
    output wire [2:0]               adc_ch_o,
    output wire [RES-1:0]           adc_dac_o,
    input  wire                     adc_cmp_i,

    input  wire [NUM_TRIG-1:0]      ext_trig_i,

    // result stream (final results, 1-clk pulse each)
    output wire                     stream_vld_o,
    output wire [2:0]               stream_ch_o,
    output wire [RES-1:0]           stream_data_o,

    output wire                     irq_o
);

    wire [31:0] prdata;
    wire        pready, pslverr;

    nexa_apb_adc #(
        .NUM_CH(NUM_CH), .RES(RES), .FIFO_AW(FIFO_AW), .HAS_FIFO(HAS_FIFO),
        .CMP_SYNC(CMP_SYNC), .NUM_TRIG(NUM_TRIG), .OVS_MAX(OVS_MAX), .HAS_TEST(HAS_TEST),
        .RES_PIPE(RES_PIPE)
    ) u_adc (
        .clk(clk), .rst_n(rst_n),
        .psel(apb_psel_i[SLOT]), .penable(apb_penable_i), .pwrite(apb_pwrite_i),
        .paddr(apb_paddr_i), .pwdata(apb_pwdata_i), .pstrb(apb_pstrb_i),
        .prdata(prdata), .pready(pready), .pslverr(pslverr),
        .adc_pd_o(adc_pd_o), .adc_smp_o(adc_smp_o), .adc_ch_o(adc_ch_o),
        .adc_dac_o(adc_dac_o), .adc_cmp_i(adc_cmp_i),
        .ext_trig_i(ext_trig_i),
        .stream_vld_o(stream_vld_o), .stream_ch_o(stream_ch_o),
        .stream_data_o(stream_data_o), .irq_o(irq_o)
    );

    assign apb_pready_o  = {{(NUM_SLOTS-1){1'b0}}, pready}  << SLOT;
    assign apb_pslverr_o = {{(NUM_SLOTS-1){1'b0}}, pslverr} << SLOT;
    assign apb_prdata_o  = {{(NUM_SLOTS*32-32){1'b0}}, prdata} << (SLOT*32);

endmodule
