# ==========================================================
# NEXA-SoC | APB CRC SIMULATION
# QuestaSim 2025.2 - run from ip/nexa_crc/sim (run_sim.sh does the cd).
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
    if {[llength $hits] > 1} { echo "  WARNING: $name found [llength $hits] times: $hits (using the first)" }
    echo "  $name -> [lindex $hits 0]"
    return [lindex $hits 0]
}

echo ""
echo "========== COMPILE RTL =========="
vlog -reportprogress 300 -work work [find_src nexa_apb_regif.v]
vlog -reportprogress 300 -work work [find_src nexa_sync_fifo.v]
vlog -reportprogress 300 -work work ../rtl/nexa_crc_eng.v
vlog -reportprogress 300 -work work ../rtl/nexa_crc_align.v
vlog -reportprogress 300 -work work ../rtl/nexa_apb_crc.v
vlog -reportprogress 300 -work work ../rtl/nexa_crc_slot.v

echo ""
echo "========== COMPILE TESTBENCH =========="
vlog -reportprogress 300 -work work ../tb/tb_nexa_crc.v

echo ""
echo "========== LOAD SIMULATION =========="
vsim -voptargs=+acc work.tb_nexa_crc

view wave
view structure
view signals
delete wave *
configure wave -namecolwidth 240
configure wave -valuecolwidth 110
configure wave -timelineunits ns

add wave -divider "CLOCK / RESET"
add wave -color yellow sim:/tb_nexa_crc/clk
add wave sim:/tb_nexa_crc/rst_n

add wave -divider "APB BUS"
add wave sim:/tb_nexa_crc/psel
add wave sim:/tb_nexa_crc/penable
add wave sim:/tb_nexa_crc/pwrite
add wave -radix hexadecimal sim:/tb_nexa_crc/paddr
add wave -radix hexadecimal sim:/tb_nexa_crc/pwdata
add wave -radix binary      sim:/tb_nexa_crc/pstrb
add wave -radix hexadecimal sim:/tb_nexa_crc/prdata
add wave sim:/tb_nexa_crc/pslverr

add wave -divider "DUT A (UNROLL 8)"
add wave -radix unsigned    sim:/tb_nexa_crc/dut_a/fifo_cnt
add wave sim:/tb_nexa_crc/dut_a/fifo_vld
add wave sim:/tb_nexa_crc/dut_a/eng_pop
add wave sim:/tb_nexa_crc/dut_a/eng_busy
add wave -radix unsigned    sim:/tb_nexa_crc/dut_a/u_eng/left_q
add wave -radix hexadecimal sim:/tb_nexa_crc/dut_a/u_eng/sh_q
add wave -radix hexadecimal sim:/tb_nexa_crc/dut_a/u_eng/crc_q
add wave -radix hexadecimal sim:/tb_nexa_crc/dut_a/res_w

add wave -divider "TEST STATUS"
add wave -radix unsigned sim:/tb_nexa_crc/chk_cnt
add wave -radix unsigned sim:/tb_nexa_crc/err_cnt
add wave -radix unsigned sim:/tb_nexa_crc/test_id

restart -f
echo ""
echo "========== RUN FULL CRC TEST =========="
run -all
wave zoom full

echo ""
echo "======================================"
echo "     CRC SIMULATION FINISHED"
echo "======================================"
echo "Look for 'TB RESULT: PASS' in the Transcript."