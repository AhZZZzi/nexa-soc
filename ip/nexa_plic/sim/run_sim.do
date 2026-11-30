
# ==========================================================
# NEXA-SoC | APB PLIC SIMULATION
# QuestaSim 2025.2
# Run from ip/nexa_plic/sim (run_sim.sh does the cd).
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

vlog -reportprogress 300 -work work [find_src nexa_cdc_sync.v]
vlog -reportprogress 300 -work work [find_src nexa_apb_regif.v]
vlog -reportprogress 300 -work work ../rtl/nexa_plic_gateway.v
vlog -reportprogress 300 -work work ../rtl/nexa_plic_core.v
vlog -reportprogress 300 -work work ../rtl/nexa_apb_plic.v

# 3. Compile testbench
echo ""
echo "========== COMPILE TESTBENCH =========="

vlog -reportprogress 300 -work work ../tb/tb_nexa_plic.v

# 4. Load testbench
echo ""
echo "========== LOAD SIMULATION =========="

vsim -voptargs=+acc work.tb_nexa_plic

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
add wave -color yellow sim:/tb_nexa_plic/clk
add wave sim:/tb_nexa_plic/rst_n

# APB BUS
add wave -divider "APB BUS"
add wave sim:/tb_nexa_plic/psel
add wave sim:/tb_nexa_plic/penable
add wave sim:/tb_nexa_plic/pwrite
add wave -radix hexadecimal sim:/tb_nexa_plic/paddr
add wave -radix hexadecimal sim:/tb_nexa_plic/pwdata
add wave -radix hexadecimal sim:/tb_nexa_plic/prdata
add wave sim:/tb_nexa_plic/pready
add wave sim:/tb_nexa_plic/pslverr

# PLIC (DUT A)
add wave -divider "DUT A: PLIC"
add wave -radix hexadecimal sim:/tb_nexa_plic/irq_a_src
add wave sim:/tb_nexa_plic/eip_a
add wave -radix hexadecimal sim:/tb_nexa_plic/dut_a/ip_w
add wave -radix hexadecimal sim:/tb_nexa_plic/dut_a/claim_w
add wave -radix hexadecimal sim:/tb_nexa_plic/dut_a/complete_w

# DUT B: multi-target
add wave -divider "DUT B: MULTI-TARGET"
add wave -radix hexadecimal sim:/tb_nexa_plic/irq_b_src
add wave sim:/tb_nexa_plic/eip_b

# TEST STATUS
add wave -divider "TEST STATUS"
add wave -radix unsigned sim:/tb_nexa_plic/chk_cnt
add wave -radix unsigned sim:/tb_nexa_plic/err_cnt
add wave -radix unsigned sim:/tb_nexa_plic/test_id

# 8. Restart simulation from time zero
echo ""
echo "========== RESTART SIMULATION =========="

restart -f

# 9. Run complete testbench
echo ""
echo "========== RUN FULL PLIC TEST =========="

run -all

# 10. Display entire simulation timeline
wave zoom full

# 11. Finish
echo ""
echo "======================================"
echo "     PLIC SIMULATION FINISHED"
echo "======================================"
echo "Look for 'TB RESULT: PASS' in the Transcript."
