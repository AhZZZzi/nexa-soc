# ==========================================================
# NEXA-SoC | UART SUB-SYSTEM SIMULATION
# QuestaSim 2025.2
# Run from ip/nexa_uart/ss/sim (run_sim.sh does the cd).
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
vlog -reportprogress 300 -work work ../../uart0/rtl/nexa_uart0_top.v
vlog -reportprogress 300 -work work ../../uart1/rtl/nexa_uart1_top.v
vlog -reportprogress 300 -work work ../../gps/rtl/nexa_uart_gps_top.v
vlog -reportprogress 300 -work work +incdir+../../../nexa_common/rtl ../rtl/nexa_uart_ss.v

# 3. Compile testbench
echo ""
echo "========== COMPILE TESTBENCH =========="

vlog -reportprogress 300 -work work +incdir+../../../nexa_common/rtl ../tb/tb_nexa_uart_ss.v

# 4. Load testbench
echo ""
echo "========== LOAD SIMULATION =========="

vsim -voptargs=+acc work.tb_nexa_uart_ss

# 5. Waveform
view wave
view structure
view signals
delete wave *

configure wave -namecolwidth 240
configure wave -valuecolwidth 110
configure wave -timelineunits us

add wave -divider "CLOCK / RESET"
add wave -color yellow sim:/tb_nexa_uart_ss/clk
add wave sim:/tb_nexa_uart_ss/rst_n

add wave -divider "APB BUS"
add wave -radix hexadecimal sim:/tb_nexa_uart_ss/psel_v
add wave sim:/tb_nexa_uart_ss/penable
add wave sim:/tb_nexa_uart_ss/pwrite
add wave -radix hexadecimal sim:/tb_nexa_uart_ss/paddr
add wave -radix hexadecimal sim:/tb_nexa_uart_ss/pwdata

add wave -divider "PADS (dut)"
add wave sim:/tb_nexa_uart_ss/u0_txd
add wave sim:/tb_nexa_uart_ss/u1_txd
add wave sim:/tb_nexa_uart_ss/g_txd
add wave sim:/tb_nexa_uart_ss/u1_rts_n
add wave -divider "IRQ / DMA"
add wave sim:/tb_nexa_uart_ss/irq
add wave sim:/tb_nexa_uart_ss/dmar
add wave sim:/tb_nexa_uart_ss/dmat

add wave -divider "TEST STATUS"
add wave -radix unsigned sim:/tb_nexa_uart_ss/chk_cnt
add wave -radix unsigned sim:/tb_nexa_uart_ss/err_cnt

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
echo "     UART SUB-SYSTEM SIMULATION FINISHED"
echo "======================================"
echo "Look for 'TB RESULT: PASS' in the Transcript."
