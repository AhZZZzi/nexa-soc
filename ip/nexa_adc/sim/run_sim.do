# ==========================================================
# NEXA-SoC | APB ADC SIMULATION
# QuestaSim 2025.2
# Run from ip/nexa_adc/sim (run_sim.sh does the cd).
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
vlog -reportprogress 300 -work work [find_src nexa_sync_fifo.v]
vlog -reportprogress 300 -work work ../rtl/nexa_adc_tick.v
vlog -reportprogress 300 -work work ../rtl/nexa_adc_sar.v
vlog -reportprogress 300 -work work ../rtl/nexa_adc_seq.v
vlog -reportprogress 300 -work work ../rtl/nexa_adc_avg.v
vlog -reportprogress 300 -work work ../rtl/nexa_adc_wdog.v
vlog -reportprogress 300 -work work ../rtl/nexa_apb_adc.v

# 3. Compile analog macro model (simulation only) and testbench
echo ""
echo "========== COMPILE MODEL + TESTBENCH =========="

vlog -reportprogress 300 -work work ../model/nexa_adc_macro_model.v
vlog -reportprogress 300 -work work ../tb/tb_nexa_adc.v

# 4. Load testbench
echo ""
echo "========== LOAD SIMULATION =========="

vsim -voptargs=+acc work.tb_nexa_adc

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
add wave -color yellow sim:/tb_nexa_adc/clk
add wave sim:/tb_nexa_adc/rst_n

# APB BUS
add wave -divider "APB BUS"
add wave sim:/tb_nexa_adc/psel
add wave sim:/tb_nexa_adc/penable
add wave sim:/tb_nexa_adc/pwrite
add wave -radix hexadecimal sim:/tb_nexa_adc/paddr
add wave -radix hexadecimal sim:/tb_nexa_adc/pwdata
add wave -radix hexadecimal sim:/tb_nexa_adc/prdata
add wave sim:/tb_nexa_adc/pslverr

# ANALOG MACRO BOUNDARY (DUT A)
add wave -divider "DUT A MACRO PINS"
add wave sim:/tb_nexa_adc/pd_a
add wave sim:/tb_nexa_adc/smp_a
add wave -radix unsigned sim:/tb_nexa_adc/ch_a
add wave -radix hexadecimal sim:/tb_nexa_adc/dac_a
add wave sim:/tb_nexa_adc/cmp_a

# ADC ENGINE (DUT A)
add wave -divider "DUT A ENGINE"
add wave sim:/tb_nexa_adc/dut_a/tick
add wave -radix unsigned sim:/tb_nexa_adc/dut_a/u_sar/st_q
add wave -radix binary   sim:/tb_nexa_adc/dut_a/u_sar/mask_q
add wave -radix unsigned sim:/tb_nexa_adc/dut_a/u_seq/st_q
add wave -radix hexadecimal sim:/tb_nexa_adc/dut_a/sar_data
add wave sim:/tb_nexa_adc/dut_a/res_vld
add wave sim:/tb_nexa_adc/dut_a/eos_w
add wave sim:/tb_nexa_adc/irq_a
add wave -radix unsigned sim:/tb_nexa_adc/dut_a/fifo_cnt

# DUT B
add wave -divider "DUT B"
add wave sim:/tb_nexa_adc/smp_b
add wave sim:/tb_nexa_adc/dut_b/sar_done

# TEST STATUS
add wave -divider "TEST STATUS"
add wave -radix unsigned sim:/tb_nexa_adc/chk_cnt
add wave -radix unsigned sim:/tb_nexa_adc/err_cnt
add wave -radix unsigned sim:/tb_nexa_adc/test_id

# 8. Restart simulation from time zero
echo ""
echo "========== RESTART SIMULATION =========="

restart -f

# 9. Run complete testbench
echo ""
echo "========== RUN FULL ADC TEST =========="

run -all

# 10. Display entire simulation timeline
wave zoom full

# 11. Finish
echo ""
echo "======================================"
echo "     ADC SIMULATION FINISHED"
echo "======================================"
echo "Look for 'TB RESULT: PASS' in the Transcript."
