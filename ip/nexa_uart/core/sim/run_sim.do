# ==========================================================
# NEXA-SoC | APB UART SIMULATION
# QuestaSim 2025.2
# Run from ip/nexa_uart/core/sim (run_sim.sh does the cd).
# ==========================================================

onerror {
    echo ""
    echo "========== SIMULATION ERROR =========="
    echo "Check the Transcript for details."
}

# 1. Clean previous work library
if {[file exists work]} {
    vdel -lib work -all
}

vlib work

# Recursively collects every file called $name below $dir
# (skips Questa "work" libraries and backup folders named *_bk).
proc find_rec {dir name} {
    set hits {}
    foreach f [glob -nocomplain -directory $dir -types f $name] { lappend hits $f }
    foreach d [glob -nocomplain -directory $dir -types d *] {
        set t [file tail $d]
        if {$t eq "work" || [string match *_bk $t]} { continue }
        foreach h [find_rec $d $name] { lappend hits $h }
    }
    return $hits
}

# Finds a shared source file anywhere under ../../.. (the ip/ folder).
# Prefers hits inside an rtl/ folder and reports duplicates.
proc find_src {name} {
    set hits [lsort [find_rec ../../.. $name]]
    set rtl  [lsearch -all -inline $hits */rtl/*]
    if {[llength $rtl] > 0} { set hits $rtl }
    if {[llength $hits] == 0} { error "$name not found anywhere under ../../.. ([pwd])" }
    if {[llength $hits] > 1} { echo "  WARNING: $name found [llength $hits] times: $hits (using the first)" }
    echo "  $name -> [lindex $hits 0]"
    return [lindex $hits 0]
}

# 2. Compile RTL
echo ""
echo "========== COMPILE RTL =========="

vlog -reportprogress 300 -work work [find_src nexa_cdc_sync.v]
vlog -reportprogress 300 -work work [find_src nexa_sync_fifo.v]
vlog -reportprogress 300 -work work [find_src nexa_apb_regif.v]
vlog -reportprogress 300 -work work ../rtl/nexa_uart_baud.v
vlog -reportprogress 300 -work work ../rtl/nexa_uart_tx.v
vlog -reportprogress 300 -work work ../rtl/nexa_uart_rx.v
vlog -reportprogress 300 -work work ../rtl/nexa_apb_uart.v

# 3. Compile testbench
echo ""
echo "========== COMPILE TESTBENCH =========="

vlog -reportprogress 300 -work work ../tb/tb_nexa_uart.v

# 4. Load testbench
echo ""
echo "========== LOAD SIMULATION =========="

vsim -voptargs=+acc work.tb_nexa_uart

# 5. Open waveform windows
view wave
view structure
view signals

# 6. Clear old waveform signals
delete wave *

# 7. Configure waveform
configure wave -namecolwidth 240
configure wave -valuecolwidth 110
configure wave -timelineunits us

# CLOCK / RESET
add wave -divider "CLOCK / RESET"
add wave -color yellow sim:/tb_nexa_uart/clk
add wave sim:/tb_nexa_uart/rst_n

# APB BUS
add wave -divider "APB BUS"
add wave sim:/tb_nexa_uart/psel
add wave sim:/tb_nexa_uart/penable
add wave sim:/tb_nexa_uart/pwrite
add wave -radix hexadecimal sim:/tb_nexa_uart/paddr
add wave -radix hexadecimal sim:/tb_nexa_uart/pwdata
add wave -radix hexadecimal sim:/tb_nexa_uart/prdata
add wave sim:/tb_nexa_uart/pslverr

# DUT A : PINS
add wave -divider "DUT A : PINS"
add wave sim:/tb_nexa_uart/rxd_a
add wave sim:/tb_nexa_uart/txd_a
add wave sim:/tb_nexa_uart/cts_n_a
add wave sim:/tb_nexa_uart/rts_n_a
add wave sim:/tb_nexa_uart/irq_a

# DUT A : BAUD
add wave -divider "DUT A : BAUD"
add wave sim:/tb_nexa_uart/dut_a/tick16
add wave sim:/tb_nexa_uart/dut_a/tick_bit
add wave -radix unsigned sim:/tb_nexa_uart/dut_a/u_baud/cnt_q

# DUT A : TX
add wave -divider "DUT A : TX"
add wave -radix unsigned sim:/tb_nexa_uart/dut_a/u_tx/state_q
add wave -radix hexadecimal sim:/tb_nexa_uart/dut_a/u_tx/shreg_q
add wave -radix unsigned sim:/tb_nexa_uart/dut_a/tx_lvl

# DUT A : RX
add wave -divider "DUT A : RX"
add wave -radix unsigned sim:/tb_nexa_uart/dut_a/u_rx/state_q
add wave -radix unsigned sim:/tb_nexa_uart/dut_a/u_rx/cnt_q
add wave -radix hexadecimal sim:/tb_nexa_uart/dut_a/u_rx/data_q
add wave sim:/tb_nexa_uart/dut_a/rx_valid
add wave -radix unsigned sim:/tb_nexa_uart/dut_a/rx_lvl
add wave -radix hexadecimal sim:/tb_nexa_uart/dut_a/sticky_q

# TEST STATUS
add wave -divider "TEST STATUS"
add wave -radix unsigned sim:/tb_nexa_uart/test_id
add wave -radix unsigned sim:/tb_nexa_uart/chk_cnt
add wave -radix unsigned sim:/tb_nexa_uart/err_cnt

# 8. Restart simulation from time zero
echo ""
echo "========== RESTART SIMULATION =========="

restart -f

# 9. Run complete testbench
echo ""
echo "========== RUN FULL UART TEST =========="

run -all

# 10. Display entire simulation timeline
wave zoom full

# 11. Finish
echo ""
echo "======================================"
echo "     UART SIMULATION FINISHED"
echo "======================================"
echo "Look for 'TB RESULT: PASS' in the Transcript."
echo "Waveform is ready for inspection."
