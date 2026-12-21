#------------------------------------------------------------------------------
#  NEXA-SoC | UAV AI System-on-Chip
#------------------------------------------------------------------------------
#  File        : run_sim.do
#  Module      : tb_nexa_position
#  Description : Questa script: compile, load and run the Outer-Loop Position testbench.
#  Notes       : - Run from ip/nexa_position/sim (run_sim.sh does the cd):
#                    do run_sim.do
#                - Look for 'TB RESULT: PASS' in the Transcript.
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
vlog -reportprogress 300 -work work ../rtl/nexa_position.v

echo "========== COMPILE TESTBENCH =========="
vlog -reportprogress 300 -work work ../tb/tb_nexa_position.v

echo "========== LOAD SIMULATION =========="
vsim -voptargs=+acc -onfinish stop work.tb_nexa_position

if {[batch_mode] == 0} {
    view wave
    view structure
    view signals
    delete wave *

    configure wave -namecolwidth 240
    configure wave -valuecolwidth 110
    configure wave -timelineunits ns
    configure wave -gridperiod 100

    add wave -divider "CLOCK / RESET"
    add wave -color yellow sim:/tb_nexa_position/clk
    add wave sim:/tb_nexa_position/rst_n

    add wave -divider "APB SLAVE"
    add wave sim:/tb_nexa_position/psel
    add wave sim:/tb_nexa_position/penable
    add wave sim:/tb_nexa_position/pwrite
    add wave -radix hexadecimal sim:/tb_nexa_position/paddr
    add wave -radix hexadecimal sim:/tb_nexa_position/pwdata
    add wave -radix hexadecimal sim:/tb_nexa_position/prdata
    add wave sim:/tb_nexa_position/pready
    add wave sim:/tb_nexa_position/pslverr

    add wave -divider "FUSED STATE / RC / FAILSAFE"
    add wave sim:/tb_nexa_position/state_valid
    add wave -radix hexadecimal sim:/tb_nexa_position/vel_i
    add wave -radix hexadecimal sim:/tb_nexa_position/pos_i
    add wave -radix hexadecimal sim:/tb_nexa_position/att_i
    add wave sim:/tb_nexa_position/rc_valid
    add wave -radix hexadecimal sim:/tb_nexa_position/rc_data
    add wave -radix unsigned sim:/tb_nexa_position/fs_action

    add wave -divider "POSITION FSM & SETPOINTS"
    add wave -radix unsigned sim:/tb_nexa_position/dut/st_q
    add wave -radix unsigned sim:/tb_nexa_position/mode_eff_o
    add wave sim:/tb_nexa_position/busy
    add wave sim:/tb_nexa_position/out_valid
    add wave -radix hexadecimal sim:/tb_nexa_position/rate_sp_o
    add wave -radix unsigned sim:/tb_nexa_position/thr_o
    add wave sim:/tb_nexa_position/irq

    add wave -divider "TEST STATUS"
    add wave -radix unsigned sim:/tb_nexa_position/errors
}

echo "========== RUN POSITION TEST =========="
run -all
if {[batch_mode] == 0} {
    wave zoom full
}
echo "========== POSITION SIMULATION FINISHED =========="
