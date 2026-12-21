#------------------------------------------------------------------------------
#  NEXA-SoC | UAV AI System-on-Chip
#------------------------------------------------------------------------------
#  File        : run_sim.do
#  Module      : tb_nexa_pid
#  Description : Questa script: compile, load and run the Hardware PID testbench.
#------------------------------------------------------------------------------

onerror {
    echo "========== SIMULATION ERROR =========="
    echo "Check the Transcript for details."
}

if {[file exists work]} {
    vdel -lib work -all
}
vlib work

echo "========== COMPILE RTL =========="
vlog -reportprogress 300 -work work ../../nexa_bus/nexa_apb/rtl/nexa_apb_regif.v
vlog -reportprogress 300 -work work ../rtl/nexa_pid.v

echo "========== COMPILE TESTBENCH =========="
vlog -reportprogress 300 -work work ../tb/tb_nexa_pid.v

echo "========== LOAD SIMULATION =========="
vsim -voptargs=+acc -onfinish stop work.tb_nexa_pid

if {[batch_mode] == 0} {
    view wave
    configure wave -namecolwidth 240
    configure wave -valuecolwidth 110
    configure wave -timelineunits ns

    add wave -divider "CLOCK / RESET"
    add wave -color yellow sim:/tb_nexa_pid/clk
    add wave sim:/tb_nexa_pid/rst_n

    add wave -divider "APB SLAVE"
    add wave sim:/tb_nexa_pid/psel
    add wave sim:/tb_nexa_pid/penable
    add wave sim:/tb_nexa_pid/pwrite
    add wave -radix hexadecimal sim:/tb_nexa_pid/paddr
    add wave -radix hexadecimal sim:/tb_nexa_pid/pwdata
    add wave -radix hexadecimal sim:/tb_nexa_pid/prdata
    add wave sim:/tb_nexa_pid/pslverr

    add wave -divider "PID LOOP"
    add wave -radix unsigned sim:/tb_nexa_pid/dut/st_q
    add wave -radix unsigned sim:/tb_nexa_pid/dut/ax_q
    add wave sim:/tb_nexa_pid/busy
    add wave sim:/tb_nexa_pid/in_valid
    add wave -radix hexadecimal sim:/tb_nexa_pid/in_data
    add wave sim:/tb_nexa_pid/out_valid
    add wave -radix hexadecimal sim:/tb_nexa_pid/out_data

    add wave -divider "TEST STATUS"
    add wave -radix unsigned sim:/tb_nexa_pid/errors
}

echo "========== RUN PID TEST =========="
run -all
if {[batch_mode] == 0} {
    wave zoom full
}
echo "========== PID SIMULATION FINISHED =========="
