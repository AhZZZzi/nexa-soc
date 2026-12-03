//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_adc_macro_model.v
//  Module      : nexa_adc_macro_model
//  Description : SIMULATION-ONLY behavioural model of the analog SAR front end
//                (input mux + sample&hold + CDAC + comparator). Same pins as
//                the real macro so the RTL can be verified without analog.
//                NOT synthesisable (delays, integer maths). Not in nexa_adc.f.
//  Version     : 1.0
//  Parameters  : NUM_CH, RES
//                OFFSET  static comparator/DAC offset in LSB (signed)
//                CMP_DLY comparator delay in ns
//  Notes       : - Analog input is given as an ideal code in LSB (vin_i), one
//                  RES-bit slot per channel: vin_i[ch*RES +: RES].
//                - S/H: tracks the selected channel while smp_i = 1, holds the
//                  value present when smp_i falls.
//                - cmp_o = 1 when (held + OFFSET) >= dac_i, so the SAR result
//                  is clamp(vin + OFFSET, 0, 2^RES-1).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_adc_macro_model #(
    parameter NUM_CH  = 4,
    parameter RES     = 12,
    parameter OFFSET  = 0,
    parameter CMP_DLY = 2
) (
    input  wire                  pd_i,
    input  wire                  smp_i,
    input  wire [2:0]            ch_i,
    input  wire [RES-1:0]        dac_i,
    output wire                  cmp_o,
    input  wire [NUM_CH*RES-1:0] vin_i
);

    wire [RES-1:0] sel_vin = vin_i[ch_i*RES +: RES];

    reg [RES-1:0] held_q;
    initial held_q = {RES{1'b0}};

    // track while smp_i = 1, hold otherwise
    always @* begin
        if (!pd_i && smp_i) held_q = sel_vin;
    end

    integer vh, dc;
    always @* begin
        vh = held_q + OFFSET;
        dc = dac_i;
    end

    wire cmp_raw = (vh >= dc);

    assign #(CMP_DLY) cmp_o = pd_i ? 1'b0 : cmp_raw;

endmodule
