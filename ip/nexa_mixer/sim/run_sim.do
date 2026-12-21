#------------------------------------------------------------------------------
#  NEXA-SoC | UAV AI System-on-Chip
#------------------------------------------------------------------------------
#  File        : run_sim.do
#  Module      : tb_nexa_mixer
#  Description : Questa script: compile, load and run the Motor Mixer testbench.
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
vlog -reportprogress 300 -work work ../rtl/nexa_mixer.v

echo "========== COMPILE TESTBENCH =========="
vlog -reportprogress 300 -work work ../tb/tb_nexa_mixer.v

echo "========== LOAD SIMULATION =========="
vsim -voptargs=+acc -onfinish stop work.tb_nexa_mixer

if {[batch_mode] == 0} {
    view wave
    configure wave -namecolwidth 240
    configure wave -valuecolwidth 110
    configure wave -timelineunits ns

    add wave -divider "CLOCK / RESET"
    add wave -color yellow sim:/tb_nexa_mixer/clk
    add wave sim:/tb_nexa_mixer/rst_n

    add wave -divider "APB SLAVE"
    add wave sim:/tb_nexa_mixer/psel
    add wave sim:/tb_nexa_mixer/penable
    add wave sim:/tb_nexa_mixer/pwrite
    add wave -radix hexadecimal sim:/tb_nexa_mixer/paddr
    add wave -radix hexadecimal sim:/tb_nexa_mixer/pwdata
    add wave -radix hexadecimal sim:/tb_nexa_mixer/prdata
    add wave sim:/tb_nexa_mixer/pslverr

    add wave -divider "MIXER PIPELINE"
    add wave -radix unsigned sim:/tb_nexa_mixer/dut/st_q
    add wave -radix unsigned sim:/tb_nexa_mixer/dut/m_q
    add wave sim:/tb_nexa_mixer/arm_pin
    add wave sim:/tb_nexa_mixer/busy
    add wave sim:/tb_nexa_mixer/in_valid
    add wave -radix hexadecimal sim:/tb_nexa_mixer/in_data
    add wave sim:/tb_nexa_mixer/out_valid
    add wave -radix hexadecimal sim:/tb_nexa_mixer/out_data

    add wave -divider "TEST STATUS"
    add wave -radix unsigned sim:/tb_nexa_mixer/errors
}

echo "========== RUN MIXER TEST =========="
run -all
if {[batch_mode] == 0} {
    wave zoom full
}
echo "========== MIXER SIMULATION FINISHED =========="
