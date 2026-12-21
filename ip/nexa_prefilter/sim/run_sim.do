#------------------------------------------------------------------------------
#  NEXA-SoC | UAV AI System-on-Chip
#------------------------------------------------------------------------------
#  File        : run_sim.do
#  Module      : tb_nexa_prefilter
#  Description : Questa script: compile, load and run the Prefilter DSP testbench.
#  Version     : 1.0
#  Notes       : - Run from ip/nexa_prefilter/sim (run_sim.sh does the cd):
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
vlog -reportprogress 300 -work work ../rtl/nexa_prefilter.v

echo "========== COMPILE TESTBENCH =========="
vlog -reportprogress 300 -work work ../tb/tb_nexa_prefilter.v

echo "========== LOAD SIMULATION =========="
vsim -voptargs=+acc -onfinish stop work.tb_nexa_prefilter

if {[batch_mode] == 0} {
    view wave
    configure wave -namecolwidth 240
    configure wave -valuecolwidth 110
    configure wave -timelineunits ns

    add wave -divider "CLOCK / RESET"
    add wave -color yellow sim:/tb_nexa_prefilter/clk
    add wave sim:/tb_nexa_prefilter/rst_n

    add wave -divider "APB SLAVE"
    add wave sim:/tb_nexa_prefilter/psel
    add wave sim:/tb_nexa_prefilter/penable
    add wave sim:/tb_nexa_prefilter/pwrite
    add wave -radix hexadecimal sim:/tb_nexa_prefilter/paddr
    add wave -radix hexadecimal sim:/tb_nexa_prefilter/pwdata
    add wave -radix hexadecimal sim:/tb_nexa_prefilter/prdata
    add wave sim:/tb_nexa_prefilter/pslverr

    add wave -divider "DSP PIPELINE"
    add wave -radix unsigned sim:/tb_nexa_prefilter/dut/st_q
    add wave -radix unsigned sim:/tb_nexa_prefilter/dut/ax_q
    add wave -radix unsigned sim:/tb_nexa_prefilter/dut/sec_q
    add wave sim:/tb_nexa_prefilter/busy
    add wave sim:/tb_nexa_prefilter/in_valid
    add wave -radix hexadecimal sim:/tb_nexa_prefilter/in_data
    add wave sim:/tb_nexa_prefilter/out_valid
    add wave -radix hexadecimal sim:/tb_nexa_prefilter/out_data

    add wave -divider "TEST STATUS"
    add wave -radix unsigned sim:/tb_nexa_prefilter/errors
}

echo "========== RUN PREFILTER TEST =========="
run -all
if {[batch_mode] == 0} {
    wave zoom full
}
echo "========== PREFILTER SIMULATION FINISHED =========="
