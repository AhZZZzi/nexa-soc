# ==========================================================
# NEXA-SoC | UART1 (MAVLINK RADIO) SIMULATION
# QuestaSim 2025.2
# Run from ip/nexa_uart/uart1/sim (run_sim.sh does the cd).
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

# 2. Compile RTL (shared core from ip/nexa_uart/core, then the wrapper)
echo ""
echo "========== COMPILE RTL =========="

vlog -reportprogress 300 -work work [find_src nexa_cdc_sync.v]
vlog -reportprogress 300 -work work [find_src nexa_sync_fifo.v]
vlog -reportprogress 300 -work work [find_src nexa_apb_regif.v]
vlog -reportprogress 300 -work work [find_src nexa_uart_baud.v]
vlog -reportprogress 300 -work work [find_src nexa_uart_tx.v]
vlog -reportprogress 300 -work work [find_src nexa_uart_rx.v]
vlog -reportprogress 300 -work work [find_src nexa_apb_uart.v]
vlog -reportprogress 300 -work work ../rtl/nexa_uart1_top.v

# 3. Compile testbench
echo ""
echo "========== COMPILE TESTBENCH =========="

vlog -reportprogress 300 -work work ../tb/tb_nexa_uart1.v

# 4. Load testbench
echo ""
echo "========== LOAD SIMULATION =========="

vsim -voptargs=+acc work.tb_nexa_uart1

# 5. Waveform
view wave
view structure
view signals
delete wave *

configure wave -namecolwidth 240
configure wave -valuecolwidth 110
configure wave -timelineunits us

add wave -divider "CLOCK / RESET"
add wave -color yellow sim:/tb_nexa_uart1/clk
add wave sim:/tb_nexa_uart1/rst_n

add wave -divider "APB BUS"
add wave sim:/tb_nexa_uart1/psel
add wave sim:/tb_nexa_uart1/penable
add wave sim:/tb_nexa_uart1/pwrite
add wave -radix hexadecimal sim:/tb_nexa_uart1/paddr
add wave -radix hexadecimal sim:/tb_nexa_uart1/pwdata
add wave -radix hexadecimal sim:/tb_nexa_uart1/prdata

add wave -divider "PINS (dut)"
add wave sim:/tb_nexa_uart1/rxd1
add wave sim:/tb_nexa_uart1/txd1
add wave sim:/tb_nexa_uart1/cts_n1
add wave sim:/tb_nexa_uart1/rts_n1
add wave sim:/tb_nexa_uart1/irq1

add wave -divider "CORE (dut)"
add wave sim:/tb_nexa_uart1/dut/u_uart/tick16
add wave -radix unsigned sim:/tb_nexa_uart1/dut/u_uart/u_tx/state_q
add wave -radix unsigned sim:/tb_nexa_uart1/dut/u_uart/u_rx/state_q
add wave -radix hexadecimal sim:/tb_nexa_uart1/dut/u_uart/u_rx/data_q
add wave -radix unsigned sim:/tb_nexa_uart1/dut/u_uart/tx_lvl
add wave -radix unsigned sim:/tb_nexa_uart1/dut/u_uart/rx_lvl
add wave -radix hexadecimal sim:/tb_nexa_uart1/dut/u_uart/sticky_q

add wave -divider "TEST STATUS"
add wave -radix unsigned sim:/tb_nexa_uart1/chk_cnt
add wave -radix unsigned sim:/tb_nexa_uart1/err_cnt

# 6. Run
echo ""
echo "========== RESTART SIMULATION =========="
restart -f

echo ""
echo "========== RUN FULL TEST =========="
run -all
wave zoom full

echo ""
echo "======================================"
echo "     UART1 (MAVLINK RADIO) SIMULATION FINISHED"
echo "======================================"
echo "Look for 'TB RESULT: PASS' in the Transcript."
