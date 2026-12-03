
# ==========================================================
# NEXA-SoC | FAILSAFE SIMULATION - bus integration testbench
# Failsafe in APB slot 19 + real nexa_apb_timer (slot 1) behind the real nexa_apb_mux.
# QuestaSim 2025.2
# Run from ip/nexa_failsafe/sim (run_sim.sh bus does the cd).
# ==========================================================

onerror {
    echo ""
    echo "========== SIMULATION ERROR =========="
    echo "Check the Transcript for details."
}

if {[file exists work]} {
    vdel -lib work -all
}

vlib work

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

proc find_src {name} {
    set hits [lsort [find_rec ../.. $name]]
    set rtl  [lsearch -all -inline $hits */rtl/*]
    if {[llength $rtl] > 0} { set hits $rtl }
    if {[llength $hits] == 0} { error "$name not found anywhere under ../.. ([pwd])" }
    if {[llength $hits] > 1} { echo "  WARNING: $name found [llength $hits] times: $hits (using the first)" }
    echo "  $name -> [lindex $hits 0]"
    return [lindex $hits 0]
}

# include directory of nexa_addr_map.vh
set inc [file dirname [find_src nexa_addr_map.vh]]

echo ""
echo "========== COMPILE RTL =========="

vlog -reportprogress 300 -work work +incdir+$inc [find_src nexa_apb_regif.v]
vlog -reportprogress 300 -work work +incdir+$inc [find_src nexa_cdc_sync.v]
vlog -reportprogress 300 -work work +incdir+$inc [find_src nexa_apb_mux.v]
vlog -reportprogress 300 -work work +incdir+$inc [find_src nexa_timer_ch.v]
vlog -reportprogress 300 -work work +incdir+$inc [find_src nexa_apb_timer.v]
vlog -reportprogress 300 -work work ../rtl/nexa_failsafe_wdt.v
vlog -reportprogress 300 -work work ../rtl/nexa_failsafe_mon.v
vlog -reportprogress 300 -work work ../rtl/nexa_failsafe_arm.v
vlog -reportprogress 300 -work work ../rtl/nexa_apb_failsafe.v

echo ""
echo "========== COMPILE TESTBENCH =========="

vlog -reportprogress 300 -work work +incdir+$inc ../tb/tb_nexa_failsafe_bus.v

echo ""
echo "========== LOAD SIMULATION =========="

vsim -voptargs=+acc work.tb_nexa_failsafe_bus

view wave
view structure
view signals

delete wave *

configure wave -namecolwidth 240
configure wave -valuecolwidth 110
configure wave -timelineunits ns
configure wave -gridperiod 100

add wave -divider "CLOCK / RESET"
add wave -color yellow sim:/tb_nexa_failsafe_bus/clk
add wave sim:/tb_nexa_failsafe_bus/rst_n

add wave -divider "APB MASTER"
add wave sim:/tb_nexa_failsafe_bus/m_sel
add wave sim:/tb_nexa_failsafe_bus/penable
add wave sim:/tb_nexa_failsafe_bus/pwrite
add wave -radix hexadecimal sim:/tb_nexa_failsafe_bus/paddr
add wave -radix hexadecimal sim:/tb_nexa_failsafe_bus/pwdata
add wave -radix hexadecimal sim:/tb_nexa_failsafe_bus/prdata
add wave sim:/tb_nexa_failsafe_bus/pready
add wave sim:/tb_nexa_failsafe_bus/pslverr
add wave -radix hexadecimal sim:/tb_nexa_failsafe_bus/psel

add wave -divider "FAILSAFE (slot 19)"
add wave sim:/tb_nexa_failsafe_bus/fs_pslverr
add wave -radix hexadecimal sim:/tb_nexa_failsafe_bus/fs_prdata
add wave sim:/tb_nexa_failsafe_bus/armed_o
add wave sim:/tb_nexa_failsafe_bus/motor_en_o
add wave -radix unsigned sim:/tb_nexa_failsafe_bus/arm_state_o
add wave -radix unsigned sim:/tb_nexa_failsafe_bus/fs_action_o

add wave -divider "TIMER (slot 1)"
add wave sim:/tb_nexa_failsafe_bus/timer_pslverr
add wave -radix hexadecimal sim:/tb_nexa_failsafe_bus/timer_prdata

add wave -divider "TEST STATUS"
add wave -radix unsigned sim:/tb_nexa_failsafe_bus/chk_cnt
add wave -radix unsigned sim:/tb_nexa_failsafe_bus/err_cnt

echo ""
echo "========== RESTART SIMULATION =========="

restart -f

echo ""
echo "========== RUN FULL BUS TEST =========="

run -all

wave zoom full

echo ""
echo "======================================"
echo "   FAILSAFE BUS SIMULATION FINISHED"
echo "======================================"
echo "Look for 'TB RESULT: PASS' in the Transcript."
