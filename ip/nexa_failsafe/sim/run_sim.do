
# ==========================================================
# NEXA-SoC | FAILSAFE (WDT + ARM) SIMULATION - unit testbench
# QuestaSim 2025.2
# Run from ip/nexa_failsafe/sim (run_sim.sh does the cd).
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
vlog -reportprogress 300 -work work [find_src nexa_cdc_sync.v]
vlog -reportprogress 300 -work work ../rtl/nexa_failsafe_wdt.v
vlog -reportprogress 300 -work work ../rtl/nexa_failsafe_mon.v
vlog -reportprogress 300 -work work ../rtl/nexa_failsafe_arm.v
vlog -reportprogress 300 -work work ../rtl/nexa_apb_failsafe.v

# 3. Compile testbench
echo ""
echo "========== COMPILE TESTBENCH =========="

vlog -reportprogress 300 -work work ../tb/tb_nexa_failsafe.v

# 4. Load testbench
echo ""
echo "========== LOAD SIMULATION =========="

vsim -voptargs=+acc work.tb_nexa_failsafe

# 5. Open waveform windows
view wave
view structure
view signals

# 6. Clear old waveform signals
delete wave *

# 7. Configure waveform
configure wave -namecolwidth 240
configure wave -valuecolwidth 110
configure wave -timelineunits ns
configure wave -gridperiod 100

# CLOCK / RESET
add wave -divider "CLOCK / RESET"
add wave -color yellow sim:/tb_nexa_failsafe/clk
add wave sim:/tb_nexa_failsafe/rst_n
add wave sim:/tb_nexa_failsafe/por_n

# APB BUS
add wave -divider "APB BUS"
add wave -radix unsigned    sim:/tb_nexa_failsafe/tgt
add wave sim:/tb_nexa_failsafe/psel
add wave sim:/tb_nexa_failsafe/penable
add wave sim:/tb_nexa_failsafe/pwrite
add wave -radix hexadecimal sim:/tb_nexa_failsafe/paddr
add wave -radix hexadecimal sim:/tb_nexa_failsafe/pwdata
add wave -radix hexadecimal sim:/tb_nexa_failsafe/prdata
add wave sim:/tb_nexa_failsafe/pready
add wave sim:/tb_nexa_failsafe/pslverr

# DUT A INPUTS
add wave -divider "DUT A INPUTS"
add wave sim:/tb_nexa_failsafe/hb0_run
add wave sim:/tb_nexa_failsafe/hb1_run
add wave sim:/tb_nexa_failsafe/alive_a
add wave sim:/tb_nexa_failsafe/flt_a
add wave sim:/tb_nexa_failsafe/prearm_a
add wave sim:/tb_nexa_failsafe/rc_a
add wave sim:/tb_nexa_failsafe/thr_a
add wave sim:/tb_nexa_failsafe/kick_a
add wave sim:/tb_nexa_failsafe/halt_a

# DUT A OUTPUTS
add wave -divider "DUT A OUTPUTS"
add wave sim:/tb_nexa_failsafe/armed_a
add wave sim:/tb_nexa_failsafe/motor_a
add wave -radix unsigned sim:/tb_nexa_failsafe/arm_state_a
add wave -radix unsigned sim:/tb_nexa_failsafe/fs_action_a
add wave sim:/tb_nexa_failsafe/fs_active_a
add wave sim:/tb_nexa_failsafe/fs_kill_a
add wave sim:/tb_nexa_failsafe/wdt_rst_a
add wave sim:/tb_nexa_failsafe/irq_a
add wave sim:/tb_nexa_failsafe/tick_o_a

# ARM FSM
add wave -divider "ARM FSM (DUT A)"
add wave -radix unsigned sim:/tb_nexa_failsafe/dut_a/u_arm/state_q
add wave sim:/tb_nexa_failsafe/dut_a/u_arm/motor_en_q
add wave sim:/tb_nexa_failsafe/dut_a/u_arm/rc_prev_q
add wave sim:/tb_nexa_failsafe/dut_a/cmd_arm_q
add wave sim:/tb_nexa_failsafe/dut_a/cmd_disarm_q
add wave sim:/tb_nexa_failsafe/dut_a/cmd_kill_q
add wave sim:/tb_nexa_failsafe/dut_a/cmd_clear_q

# WATCHDOG
add wave -divider "WATCHDOG (DUT A)"
add wave -radix unsigned sim:/tb_nexa_failsafe/dut_a/wdt_stage_w
add wave -radix unsigned sim:/tb_nexa_failsafe/dut_a/wdt_cnt_w
add wave sim:/tb_nexa_failsafe/dut_a/wdt_pre_w
add wave sim:/tb_nexa_failsafe/dut_a/wdt_exp_w
add wave sim:/tb_nexa_failsafe/dut_a/wdt_early_w
add wave sim:/tb_nexa_failsafe/dut_a/kick_w

# MONITORS
add wave -divider "MONITORS (DUT A)"
add wave -radix unsigned {sim:/tb_nexa_failsafe/dut_a/u_mon/g_hb[0]/cnt_q}
add wave                 {sim:/tb_nexa_failsafe/dut_a/u_mon/g_hb[0]/trig_q}
add wave -radix unsigned {sim:/tb_nexa_failsafe/dut_a/u_mon/g_flt[0]/cnt_q}
add wave                 {sim:/tb_nexa_failsafe/dut_a/u_mon/g_flt[0]/trig_q}

# SOURCES / ACTION
add wave -divider "SOURCES / ACTION (DUT A)"
add wave -radix binary sim:/tb_nexa_failsafe/dut_a/srclive_w
add wave -radix binary sim:/tb_nexa_failsafe/dut_a/srcen_q
add wave -radix binary sim:/tb_nexa_failsafe/dut_a/srcstat_q
add wave -radix binary sim:/tb_nexa_failsafe/dut_a/act_q
add wave -radix binary sim:/tb_nexa_failsafe/dut_a/irqstat_q
add wave -radix binary sim:/tb_nexa_failsafe/dut_a/cause_q

# DUT C (external tick, no regif)
add wave -divider "DUT C (ext tick, APB_LIGHT)"
add wave sim:/tb_nexa_failsafe/tick_c
add wave -radix unsigned sim:/tb_nexa_failsafe/fs_action_c
add wave sim:/tb_nexa_failsafe/fs_kill_c
add wave sim:/tb_nexa_failsafe/wdt_rst_c

# DUT B (maximum config, async inputs through IN_SYNC=2)
add wave -divider "DUT B (IN_SYNC = 2)"
add wave -radix binary   sim:/tb_nexa_failsafe/flt_b
add wave -radix unsigned sim:/tb_nexa_failsafe/fs_action_b
add wave sim:/tb_nexa_failsafe/fs_kill_b

# TEST STATUS
add wave -divider "TEST STATUS"
add wave -radix unsigned sim:/tb_nexa_failsafe/chk_cnt
add wave -radix unsigned sim:/tb_nexa_failsafe/err_cnt
add wave -radix unsigned sim:/tb_nexa_failsafe/test_id

# 8. Restart simulation from time zero
echo ""
echo "========== RESTART SIMULATION =========="

restart -f

# 9. Run complete testbench
echo ""
echo "========== RUN FULL FAILSAFE TEST =========="

run -all

# 10. Display entire simulation timeline
wave zoom full

# 11. Finish
echo ""
echo "======================================"
echo "    FAILSAFE SIMULATION FINISHED"
echo "======================================"
echo "Look for 'TB RESULT: PASS' in the Transcript."
