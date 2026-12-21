#------------------------------------------------------------------------------
#  NEXA-SoC | UAV AI System-on-Chip
#------------------------------------------------------------------------------
#  File        : run_sim.do
#  Module      : tb_nexa_fusion
#  Description : Questa script: compile, load and run the Sensor Fusion testbench.
#  Notes       : - Run from ip/nexa_fusion/sim (run_sim.sh does the cd):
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
vlog -reportprogress 300 -work work ../rtl/nexa_fusion.v

echo "========== COMPILE TESTBENCH =========="
vlog -reportprogress 300 -work work ../tb/tb_nexa_fusion.v

echo "========== LOAD SIMULATION =========="
vsim -voptargs=+acc -onfinish stop work.tb_nexa_fusion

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
    add wave -color yellow sim:/tb_nexa_fusion/clk
    add wave sim:/tb_nexa_fusion/rst_n

    add wave -divider "APB SLAVE"
    add wave sim:/tb_nexa_fusion/psel
    add wave sim:/tb_nexa_fusion/penable
    add wave sim:/tb_nexa_fusion/pwrite
    add wave -radix hexadecimal sim:/tb_nexa_fusion/paddr
    add wave -radix hexadecimal sim:/tb_nexa_fusion/pwdata
    add wave -radix hexadecimal sim:/tb_nexa_fusion/prdata
    add wave sim:/tb_nexa_fusion/pready
    add wave sim:/tb_nexa_fusion/pslverr

    add wave -divider "SENSOR INPUTS"
    add wave sim:/tb_nexa_fusion/gyro_valid
    add wave -radix hexadecimal sim:/tb_nexa_fusion/gyro_data
    add wave sim:/tb_nexa_fusion/acc_valid
    add wave -radix hexadecimal sim:/tb_nexa_fusion/acc_data
    add wave sim:/tb_nexa_fusion/flow_valid
    add wave -radix hexadecimal sim:/tb_nexa_fusion/flow_data
    add wave sim:/tb_nexa_fusion/alt_valid
    add wave -radix decimal sim:/tb_nexa_fusion/alt_i

    add wave -divider "FUSION ENGINE & OUTPUTS"
    add wave -radix unsigned sim:/tb_nexa_fusion/dut/st_q
    add wave -radix unsigned sim:/tb_nexa_fusion/dut/ax_q
    add wave -radix decimal  sim:/tb_nexa_fusion/dut/vflow_q
    add wave sim:/tb_nexa_fusion/busy
    add wave sim:/tb_nexa_fusion/out_valid
    add wave -radix hexadecimal sim:/tb_nexa_fusion/vel_o
    add wave -radix hexadecimal sim:/tb_nexa_fusion/pos_o
    add wave -radix hexadecimal sim:/tb_nexa_fusion/att_o
    add wave sim:/tb_nexa_fusion/irq

    add wave -divider "TEST STATUS"
    add wave -radix unsigned sim:/tb_nexa_fusion/errors
}

echo "========== RUN FUSION TEST =========="
run -all
if {[batch_mode] == 0} {
    wave zoom full
}
echo "========== FUSION SIMULATION FINISHED =========="
