
# ==========================================================
# NEXA-SoC | APB TIMER SIMULATION
# QuestaSim 2025.2
# Run from ip/nexa_timer/sim (run_sim.sh does the cd).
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

# 2. Compile RTL
echo ""
echo "========== COMPILE RTL =========="

vlog -reportprogress 300 -work work [find_src nexa_apb_regif.v]
vlog -reportprogress 300 -work work ../rtl/nexa_timer_ch.v
vlog -reportprogress 300 -work work ../rtl/nexa_apb_timer.v

# 3. Compile testbench
echo ""
echo "========== COMPILE TESTBENCH =========="

vlog -reportprogress 300 -work work ../tb/tb_nexa_timer.v

# 4. Load testbench
echo ""
echo "========== LOAD SIMULATION =========="

vsim -voptargs=+acc work.tb_nexa_timer

# 5. Open waveform windows
view wave
view structure
view signals

# 6. Clear old waveform signals
delete wave *

# 7. Configure waveform
configure wave -namecolwidth 220
configure wave -valuecolwidth 110
configure wave -timelineunits ns
configure wave -gridperiod 100

# CLOCK / RESET
add wave -divider "CLOCK / RESET"
add wave -color yellow sim:/tb_nexa_timer/clk
add wave sim:/tb_nexa_timer/rst_n

# APB BUS
add wave -divider "APB BUS"
add wave sim:/tb_nexa_timer/psel
add wave sim:/tb_nexa_timer/penable
add wave sim:/tb_nexa_timer/pwrite
add wave -radix hexadecimal sim:/tb_nexa_timer/paddr
add wave -radix hexadecimal sim:/tb_nexa_timer/pwdata
add wave -radix hexadecimal sim:/tb_nexa_timer/prdata
add wave sim:/tb_nexa_timer/pready
add wave sim:/tb_nexa_timer/pslverr

# TIMER CHANNELS (DUT A)
add wave -divider "DUT A CHANNELS"
add wave sim:/tb_nexa_timer/irq_a
add wave -radix unsigned sim:/tb_nexa_timer/dut_a/g_ch[0]/u_ch/cnt_q
add wave -radix unsigned sim:/tb_nexa_timer/dut_a/g_ch[0]/u_ch/tc_o
add wave -radix unsigned sim:/tb_nexa_timer/dut_a/g_ch[1]/u_ch/cnt_q
add wave -radix unsigned sim:/tb_nexa_timer/dut_a/g_ch[1]/u_ch/tc_o

# TEST STATUS
add wave -divider "TEST STATUS"
add wave -radix unsigned sim:/tb_nexa_timer/chk_cnt
add wave -radix unsigned sim:/tb_nexa_timer/err_cnt
add wave -radix unsigned sim:/tb_nexa_timer/test_id

# 8. Restart simulation from time zero
echo ""
echo "========== RESTART SIMULATION =========="

restart -f

# 9. Run complete testbench
echo ""
echo "========== RUN FULL TIMER TEST =========="

run -all

# 10. Display entire simulation timeline
wave zoom full

# 11. Finish
echo ""
echo "======================================"
echo "     TIMER SIMULATION FINISHED"
echo "======================================"
echo "Look for 'TB RESULT: PASS' in the Transcript."
