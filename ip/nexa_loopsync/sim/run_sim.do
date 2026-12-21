# ==========================================================
# NEXA-SoC | APB LOOPSYNC SIMULATION
# QuestaSim 2025.2 - run from ip/nexa_loopsync/sim (run_sim.sh does the cd).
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
vlog -reportprogress 300 -work work ../rtl/nexa_loopsync_core.v
vlog -reportprogress 300 -work work ../rtl/nexa_apb_loopsync.v
vlog -reportprogress 300 -work work ../rtl/nexa_loopsync_slot.v

echo ""
echo "========== COMPILE TESTBENCH =========="
vlog -reportprogress 300 -work work ../tb/tb_nexa_loopsync.v

echo ""
echo "========== LOAD SIMULATION =========="
vsim -voptargs=+acc -onfinish stop work.tb_nexa_loopsync

view wave
view structure
view signals
delete wave *
configure wave -namecolwidth 240
configure wave -valuecolwidth 110
configure wave -timelineunits ns

add wave -divider "CLOCK / RESET"
add wave -color yellow sim:/tb_nexa_loopsync/clk
add wave -color orange sim:/tb_nexa_loopsync/rst_n

add wave -divider "APB BUS"
add wave sim:/tb_nexa_loopsync/psel
add wave sim:/tb_nexa_loopsync/penable
add wave sim:/tb_nexa_loopsync/pwrite
add wave -radix hex sim:/tb_nexa_loopsync/paddr
add wave -radix hex sim:/tb_nexa_loopsync/pwdata
add wave -radix hex sim:/tb_nexa_loopsync/prdata
add wave sim:/tb_nexa_loopsync/pready
add wave sim:/tb_nexa_loopsync/pslverr
add wave -color cyan sim:/tb_nexa_loopsync/irq_o

add wave -divider "DRDY & TRIGGERS"
add wave sim:/tb_nexa_loopsync/drdy_i
add wave sim:/tb_nexa_loopsync/done_i
add wave -color gold sim:/tb_nexa_loopsync/loop_trig_o
add wave -color lime sim:/tb_nexa_loopsync/sub_trig_o

add wave -divider "PROFILER"
add wave sim:/tb_nexa_loopsync/dut/u_core/inflight_q
add wave sim:/tb_nexa_loopsync/dut/u_core/failover_q
add wave -radix unsigned sim:/tb_nexa_loopsync/dut/u_core/loop_cnt_o
add wave -radix unsigned sim:/tb_nexa_loopsync/dut/u_core/last_lat_o
add wave -radix unsigned sim:/tb_nexa_loopsync/dut/u_core/max_lat_o
add wave -radix unsigned sim:/tb_nexa_loopsync/dut/u_core/ovr_cnt_o

echo ""
echo "========== RUN =========="
run -all
wave zoom full
