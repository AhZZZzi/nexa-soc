//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_gpio_bank.v
//  Module      : nexa_gpio_bank
//  Description : GPIO pin logic: input synchroniser, edge detect and interrupt
//                status. No bus knowledge, no tri-state: the pad ring owns the
//                I/O cell. Reusable for any NUM_GPIO.
//  Clock/Reset : clk / rst_n (async assert, active-low, already synchronised
//                to clk by the parent)
//  Version     : 1.0
//  Notes       : - Interrupt types per pin: level (high/low) or edge
//                  (rising/falling/both). Edge status is sticky until int_clr_i.
//                - Edge detection is armed SYNC_STAGES+1 cycles after reset so
//                  a pin that is already high at reset gives no false edge.
//                - A new edge in the same cycle as a clear is NOT lost.
//                - irq_o is registered (glitch free toward the PLIC).
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_gpio_bank #(
    parameter NUM_GPIO    = 16,          // 1..32
    parameter SYNC_STAGES = 2            // >= 2
) (
    input  wire                 clk,
    input  wire                 rst_n,

    input  wire [NUM_GPIO-1:0]  gpio_i,       // from pad input buffer (async)

    input  wire [NUM_GPIO-1:0]  int_en_i,
    input  wire [NUM_GPIO-1:0]  int_type_i,   // 1 = edge, 0 = level
    input  wire [NUM_GPIO-1:0]  int_pol_i,    // 1 = rising/high, 0 = falling/low
    input  wire [NUM_GPIO-1:0]  int_both_i,   // 1 = both edges (edge type only)
    input  wire [NUM_GPIO-1:0]  int_clr_i,    // write-1-to-clear pulse

    output wire [NUM_GPIO-1:0]  din_o,        // synchronised pin level
    output wire [NUM_GPIO-1:0]  int_stat_o,   // edge: sticky, level: live
    output wire                 irq_o
);

    //--------------------------------------------------------------------------
    // Input synchroniser
    //--------------------------------------------------------------------------
    wire [NUM_GPIO-1:0] din_w;

    nexa_cdc_sync #(.WIDTH(NUM_GPIO), .STAGES(SYNC_STAGES)) u_sync (
        .clk(clk), .rst_n(rst_n), .d_i(gpio_i), .q_o(din_w)
    );

    assign din_o = din_w;

    //--------------------------------------------------------------------------
    // Edge detect (armed after the synchroniser has been filled)
    //--------------------------------------------------------------------------
    reg [NUM_GPIO-1:0]  prev_q;
    reg [SYNC_STAGES:0] arm_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            prev_q <= {NUM_GPIO{1'b0}};
            arm_q  <= {(SYNC_STAGES+1){1'b0}};
        end else begin
            prev_q <= din_w;
            arm_q  <= {arm_q[SYNC_STAGES-1:0], 1'b1};
        end
    end

    wire                armed = arm_q[SYNC_STAGES];
    wire [NUM_GPIO-1:0] rise  =  din_w & ~prev_q;
    wire [NUM_GPIO-1:0] fall  = ~din_w &  prev_q;

    wire [NUM_GPIO-1:0] edge_ev = {NUM_GPIO{armed}} &
        (  ( int_both_i & (rise | fall))
         | (~int_both_i & ((int_pol_i & rise) | (~int_pol_i & fall))) );

    //--------------------------------------------------------------------------
    // Status: edge bits are sticky, level bits follow the pin
    //--------------------------------------------------------------------------
    reg [NUM_GPIO-1:0] sticky_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) sticky_q <= {NUM_GPIO{1'b0}};
        else        sticky_q <= ((sticky_q & ~int_clr_i) | edge_ev) & int_type_i;
    end

    wire [NUM_GPIO-1:0] level_act = (int_pol_i & din_w) | (~int_pol_i & ~din_w);

    assign int_stat_o = (sticky_q & int_type_i) | (level_act & ~int_type_i);

    //--------------------------------------------------------------------------
    // Interrupt output
    //--------------------------------------------------------------------------
    reg irq_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) irq_q <= 1'b0;
        else        irq_q <= |(int_stat_o & int_en_i);
    end

    assign irq_o = irq_q;

endmodule
