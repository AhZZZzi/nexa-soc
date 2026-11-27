
# ==========================================================
# NEXA-SoC | APB GPIO + BOOT MODE SIMULATION
# QuestaSim 2025.2
# Run from ip/nexa_gpio/sim (run_sim.sh does the cd).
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

# Finds a shared source file anywhere under ../.. (the ip/ folder).
# Prefers hits inside an rtl/ folder and reports duplicates.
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
vlog -reportprogress 300 -work work ../rtl/nexa_gpio_bank.v
vlog -reportprogress 300 -work work ../rtl/nexa_boot_mode.v
vlog -reportprogress 300 -work work ../rtl/nexa_apb_gpio.v

# 3. Compile testbench
echo ""
echo "========== COMPILE TESTBENCH =========="

vlog -reportprogress 300 -work work ../tb/tb_nexa_gpio.v

# 4. Load testbench
echo ""
echo "========== LOAD SIMULATION =========="

vsim -voptargs=+acc work.tb_nexa_gpio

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
add wave -color yellow sim:/tb_nexa_gpio/clk
add wave sim:/tb_nexa_gpio/rst_n

# APB BUS
add wave -divider "APB BUS"
add wave sim:/tb_nexa_gpio/psel
add wave sim:/tb_nexa_gpio/penable
add wave sim:/tb_nexa_gpio/pwrite
add wave -radix hexadecimal sim:/tb_nexa_gpio/paddr
add wave -radix hexadecimal sim:/tb_nexa_gpio/pwdata
add wave -radix hexadecimal sim:/tb_nexa_gpio/prdata
add wave sim:/tb_nexa_gpio/pready
add wave sim:/tb_nexa_gpio/pslverr

# GPIO PADS
add wave -divider "GPIO PADS"
add wave -radix hexadecimal sim:/tb_nexa_gpio/gpio_i
add wave -radix hexadecimal sim:/tb_nexa_gpio/gpio_o
add wave -radix hexadecimal sim:/tb_nexa_gpio/gpio_oe
add wave -radix hexadecimal sim:/tb_nexa_gpio/gpio_pu
add wave -radix hexadecimal sim:/tb_nexa_gpio/gpio_pd

# INTERRUPT
add wave -divider "INTERRUPT"
add wave -radix hexadecimal sim:/tb_nexa_gpio/dut/ien_q
add wave -radix hexadecimal sim:/tb_nexa_gpio/dut/ity_q
add wave -radix hexadecimal sim:/tb_nexa_gpio/dut/ipol_q
add wave -radix hexadecimal sim:/tb_nexa_gpio/dut/u_bank/sticky_q
add wave sim:/tb_nexa_gpio/irq

# BOOT MODE
add wave -divider "BOOT MODE"
add wave -radix binary sim:/tb_nexa_gpio/boot_pin
add wave -radix binary sim:/tb_nexa_gpio/boot_mode
add wave sim:/tb_nexa_gpio/boot_ready
add wave -radix unsigned sim:/tb_nexa_gpio/dut/u_boot/stable_q
add wave sim:/tb_nexa_gpio/n_ready
add wave sim:/tb_nexa_gpio/n_tmo

# TEST STATUS
add wave -divider "TEST STATUS"
add wave -radix unsigned sim:/tb_nexa_gpio/chk_cnt
add wave -radix unsigned sim:/tb_nexa_gpio/err_cnt
add wave -radix unsigned sim:/tb_nexa_gpio/test_id
add wave sim:/tb_nexa_gpio/irq_b
add wave sim:/tb_nexa_gpio/irq_c
add wave sim:/tb_nexa_gpio/irq_d

# 8. Restart simulation from time zero
echo ""
echo "========== RESTART SIMULATION =========="

restart -f

# 9. Run complete testbench
echo ""
echo "========== RUN FULL GPIO TEST =========="

run -all

# 10. Display entire simulation timeline
wave zoom full

# 11. Finish
echo ""
echo "======================================"
echo "     GPIO SIMULATION FINISHED"
echo "======================================"
echo "Look for 'TB RESULT: PASS' in the Transcript."
echo "Waveform is ready for inspection."