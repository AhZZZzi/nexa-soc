# ==========================================================
# NEXA-SoC | APB FLASH CONTROLLER SIMULATION
# QuestaSim 2025.2 - run from ip/nexa_flash/sim (run_sim.sh does the cd).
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
vlog -reportprogress 300 -work work [find_src nexa_spi_master.v]
vlog -reportprogress 300 -work work ../rtl/nexa_flash_core.v
vlog -reportprogress 300 -work work ../rtl/nexa_apb_flash.v
vlog -reportprogress 300 -work work ../rtl/nexa_flash_slot.v

echo ""
echo "========== COMPILE TESTBENCH =========="
vlog -reportprogress 300 -work work ../tb/tb_nexa_flash_model.v
vlog -reportprogress 300 -work work ../tb/tb_nexa_flash.v

echo ""
echo "========== LOAD SIMULATION =========="
vsim -voptargs=+acc -onfinish stop work.tb_nexa_flash

view wave
view structure
view signals
delete wave *
configure wave -namecolwidth 240
configure wave -valuecolwidth 110
configure wave -timelineunits ns

add wave -divider "CLOCK / RESET"
add wave -color yellow sim:/tb_nexa_flash/clk
add wave -color orange sim:/tb_nexa_flash/rst_n

add wave -divider "APB BUS"
add wave sim:/tb_nexa_flash/psel
add wave sim:/tb_nexa_flash/penable
add wave sim:/tb_nexa_flash/pwrite
add wave -radix hex sim:/tb_nexa_flash/paddr
add wave -radix hex sim:/tb_nexa_flash/pwdata
add wave -radix hex sim:/tb_nexa_flash/prdata
add wave sim:/tb_nexa_flash/pready
add wave sim:/tb_nexa_flash/pslverr
add wave -color cyan sim:/tb_nexa_flash/irq_o

add wave -divider "SPI PINS"
add wave -color gold sim:/tb_nexa_flash/cs_n_o
add wave -color lime sim:/tb_nexa_flash/sck_o
add wave sim:/tb_nexa_flash/mosi_o
add wave sim:/tb_nexa_flash/miso_bus

add wave -divider "CORE FSM"
add wave sim:/tb_nexa_flash/dut/u_core/st_q
add wave sim:/tb_nexa_flash/dut/u_core/cs_active_q
add wave sim:/tb_nexa_flash/dut/u_core/cs_slot_q
add wave sim:/tb_nexa_flash/dut/u_core/tx_count_o
add wave sim:/tb_nexa_flash/dut/u_core/rx_count_o

echo ""
echo "========== RUN =========="
run -all
wave zoom full
