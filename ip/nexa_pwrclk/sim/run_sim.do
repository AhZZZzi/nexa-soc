# ==========================================================
# NEXA-SoC | APB PWRCLK SIMULATION
# QuestaSim 2025.2 - run from ip/nexa_pwrclk/sim (run_sim.sh does the cd).
# ==========================================================
onerror {
    echo ""
    echo "========== SIMULATION ERROR =========="
    echo "Check the Transcript for details."
}

if {[file exists work]} { vdel -lib work -all }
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
    echo "  $name -> [lindex $hits 0]"
    return [lindex $hits 0]
}

echo ""
echo "========== COMPILE RTL =========="
vlog -reportprogress 300 -work work [find_src nexa_apb_regif.v]
vlog -reportprogress 300 -work work [find_src nexa_cdc_sync.v]
vlog -reportprogress 300 -work work ../rtl/nexa_icg.v
vlog -reportprogress 300 -work work ../rtl/nexa_clk_mux2.v
vlog -reportprogress 300 -work work ../rtl/nexa_pwr_seq.v
vlog -reportprogress 300 -work work ../rtl/nexa_apb_pwrclk.v
vlog -reportprogress 300 -work work ../rtl/nexa_pwrclk_slot.v

echo ""
echo "========== COMPILE TESTBENCH =========="
vlog -reportprogress 300 -work work ../tb/tb_nexa_pwrclk.v

echo ""
echo "========== LOAD SIMULATION =========="
vsim -voptargs=+acc -onfinish stop work.tb_nexa_pwrclk

view wave
view structure
view signals
delete wave *
configure wave -namecolwidth 240
configure wave -valuecolwidth 110
configure wave -timelineunits ns

add wave -divider "CLOCKS / RESET"
add wave -color yellow sim:/tb_nexa_pwrclk/clk
add wave -color cyan   sim:/tb_nexa_pwrclk/pll_clk
add wave -color green  sim:/tb_nexa_pwrclk/sys_clk
add wave sim:/tb_nexa_pwrclk/rst_n
add wave -color red    sim:/tb_nexa_pwrclk/sw_rst

add wave -divider "PLL & CLOCK GATING"
add wave sim:/tb_nexa_pwrclk/pll_en
add wave sim:/tb_nexa_pwrclk/pll_lock
add wave -radix hexadecimal sim:/tb_nexa_pwrclk/clk_en
add wave sim:/tb_nexa_pwrclk/gclk(3)

add wave -divider "POWER DOMAINS"
add wave -radix binary sim:/tb_nexa_pwrclk/pd_on
add wave -radix binary sim:/tb_nexa_pwrclk/pwr_iso
add wave -radix binary sim:/tb_nexa_pwrclk/pwr_ret
add wave -radix binary sim:/tb_nexa_pwrclk/pwr_sw
add wave -radix binary sim:/tb_nexa_pwrclk/pwr_ack

add wave -divider "TEST STATUS"
add wave -radix unsigned sim:/tb_nexa_pwrclk/test_id
add wave -radix unsigned sim:/tb_nexa_pwrclk/chk_cnt
add wave -radix unsigned sim:/tb_nexa_pwrclk/err_cnt

echo ""
echo "========== RUN PWRCLK TEST =========="
run -all
wave zoom full
echo "========== PWRCLK SIMULATION FINISHED =========="
