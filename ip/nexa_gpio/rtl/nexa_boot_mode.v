//------------------------------------------------------------------------------
//  NEXA-SoC | UAV AI System-on-Chip
//------------------------------------------------------------------------------
//  File        : nexa_boot_mode.v
//  Module      : nexa_boot_mode
//  Description : Boot-mode pin sampler. Synchronises the boot pins, waits until
//                they are stable, then LATCHES the value so later pin changes
//                (the pins become normal GPIO) cannot change the boot mode.
//  Clock/Reset : clk / rst_n (async assert, active-low, already synchronised
//                to clk by the parent)
//  Version     : 1.0
//  Notes       : - Lock condition: pins unchanged for STABLE_CYCLES clocks.
//                - TIMEOUT_CYCLES > 0: lock anyway after that many clocks and
//                  raise boot_timeout_o (noisy / floating pins never hang boot).
//                  TIMEOUT_CYCLES = 0 disables the timeout.
//                - Before lock, boot_mode_o = DEFAULT_MODE, boot_ready_o = 0.
//                  The SoC may hold the CPU in reset until boot_ready_o = 1.
//                - Boot pins are dedicated inputs, not part of the GPIO bank.
//------------------------------------------------------------------------------
`timescale 1ns/1ps

module nexa_boot_mode #(
    parameter BOOT_W         = 2,
    parameter SYNC_STAGES    = 2,                    // >= 2
    parameter STABLE_CYCLES  = 16,
    parameter TIMEOUT_CYCLES = 65536,                // 0 = no timeout
    parameter [BOOT_W-1:0] DEFAULT_MODE = {BOOT_W{1'b0}}
) (
    input  wire                 clk,
    input  wire                 rst_n,

    input  wire [BOOT_W-1:0]    boot_pin_i,          // from pad (async)

    output wire [BOOT_W-1:0]    boot_raw_o,          // live, synchronised
    output wire [BOOT_W-1:0]    boot_mode_o,         // latched
    output wire                 boot_ready_o,        // latched value is valid
    output wire                 boot_timeout_o       // locked by timeout
);

    // the synchroniser needs SYNC_STAGES+1 cycles to show the real pin value
    localparam STABLE_EFF = (STABLE_CYCLES < SYNC_STAGES + 2) ? (SYNC_STAGES + 2)
                                                              : STABLE_CYCLES;
    localparam CNT_W      = $clog2(STABLE_EFF + 1);
    localparam TO_W       = (TIMEOUT_CYCLES > 1) ? $clog2(TIMEOUT_CYCLES + 1) : 1;

    wire [BOOT_W-1:0] raw_w;

    nexa_cdc_sync #(.WIDTH(BOOT_W), .STAGES(SYNC_STAGES)) u_sync (
        .clk(clk), .rst_n(rst_n), .d_i(boot_pin_i), .q_o(raw_w)
    );

    reg [BOOT_W-1:0] prev_q;
    reg [BOOT_W-1:0] mode_q;
    reg [CNT_W-1:0]  stable_q;
    reg [TO_W-1:0]   to_q;
    reg              lock_q;
    reg              tmo_q;

    wire changed     = (raw_w != prev_q);
    wire stable_hit  = (stable_q == STABLE_EFF[CNT_W-1:0]);
    wire timeout_hit = (TIMEOUT_CYCLES != 0) && (to_q == TIMEOUT_CYCLES[TO_W-1:0]);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            prev_q   <= {BOOT_W{1'b0}};
            mode_q   <= DEFAULT_MODE;
            stable_q <= {CNT_W{1'b0}};
            to_q     <= {TO_W{1'b0}};
            lock_q   <= 1'b0;
            tmo_q    <= 1'b0;
        end else begin
            prev_q <= raw_w;
            if (!lock_q) begin
                if (changed)                          stable_q <= {CNT_W{1'b0}};
                else if (!stable_hit)                 stable_q <= stable_q + 1'b1;

                if (TIMEOUT_CYCLES != 0 && !timeout_hit) to_q <= to_q + 1'b1;

                if (stable_hit) begin
                    lock_q <= 1'b1;
                    mode_q <= raw_w;
                end else if (timeout_hit) begin
                    lock_q <= 1'b1;
                    tmo_q  <= 1'b1;
                    mode_q <= raw_w;
                end
            end
        end
    end

    assign boot_raw_o     = raw_w;
    assign boot_mode_o    = mode_q;
    assign boot_ready_o   = lock_q;
    assign boot_timeout_o = tmo_q;

endmodule
