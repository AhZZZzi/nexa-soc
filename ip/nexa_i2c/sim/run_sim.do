# ==========================================================
# NEXA-SoC | APB I2C SIMULATION
# QuestaSim 2025.2 - run from ip/nexa_i2c/sim (run_sim.sh does the cd).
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
vlog -reportprogress 300 -work work [find_src nexa_sync_fifo.v]
vlog -reportprogress 300 -work work [find_src nexa_i2c_master.v]
vlog -reportprogress 300 -work work ../rtl/nexa_i2c_core.v
vlog -reportprogress 300 -work work ../rtl/nexa_apb_i2c.v
vlog -reportprogress 300 -work work ../rtl/nexa_i2c_slot.v

echo ""
echo "========== COMPILE TESTBENCH =========="
vlog -reportprogress 300 -work work ../tb/tb_nexa_i2c_slave.v
vlog -reportprogress 300 -work work ../tb/tb_nexa_i2c.v

echo ""
echo "========== LOAD SIMULATION =========="
vsim -voptargs=+acc -onfinish stop work.tb_nexa_i2c

view wave
view structure
view signals
delete wave *
configure wave -namecolwidth 240
configure wave -valuecolwidth 110
configure wave -timelineunits ns

add wave -divider "CLOCK / RESET"
add wave -color yellow sim:/tb_nexa_i2c/clk
add wave sim:/tb_nexa_i2c/rst_n

add wave -divider "APB BUS"
add wave sim:/tb_nexa_i2c/apb_psel
add wave sim:/tb_nexa_i2c/apb_penable
add wave sim:/tb_nexa_i2c/apb_pwrite
add wave -radix hexadecimal sim:/tb_nexa_i2c/apb_paddr
add wave -radix hexadecimal sim:/tb_nexa_i2c/apb_pwdata
add wave -radix hexadecimal sim:/tb_nexa_i2c/prdata
add wave sim:/tb_nexa_i2c/pslverr

add wave -divider "I2C OPEN-DRAIN BUS"
add wave -color cyan sim:/tb_nexa_i2c/scl_bus
add wave -color green sim:/tb_nexa_i2c/sda_bus
add wave sim:/tb_nexa_i2c/m_scl_oe
add wave sim:/tb_nexa_i2c/m_sda_oe
add wave sim:/tb_nexa_i2c/s_scl_oe
add wave sim:/tb_nexa_i2c/s_sda_oe
add wave -color red sim:/tb_nexa_i2c/irq

add wave -divider "CORE SEQUENCER"
add wave -radix unsigned sim:/tb_nexa_i2c/dut/u_i2c/u_core/st_q
add wave -radix unsigned sim:/tb_nexa_i2c/dut/u_i2c/tx_cnt_w
add wave -radix unsigned sim:/tb_nexa_i2c/dut/u_i2c/rx_cnt_w
add wave sim:/tb_nexa_i2c/dut/u_i2c/busy_w

add wave -divider "TEST STATUS"
add wave -radix unsigned sim:/tb_nexa_i2c/test_id
add wave -radix unsigned sim:/tb_nexa_i2c/chk_cnt
add wave -radix unsigned sim:/tb_nexa_i2c/err_cnt

echo ""
echo "========== RUN I2C TEST =========="
run -all
wave zoom full
echo "========== I2C SIMULATION FINISHED =========="
