#------------------------------------------------------------------------------
#  NEXA-SoC | UAV AI System-on-Chip
#------------------------------------------------------------------------------
#  File        : run_sim.do
#  Module      : tb_nexa_sdram
#  Description : Questa script: compile, load and run the External SDRAM testbench.
#  Notes       : - Run from ip/nexa_sdram/sim (run_sim.sh does the cd):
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
vlog -reportprogress 300 -work work ../rtl/nexa_sdram.v

echo "========== COMPILE TESTBENCH =========="
vlog -reportprogress 300 -work work ../tb/nexa_sdram_model.v
vlog -reportprogress 300 -work work ../tb/tb_nexa_sdram.v

echo "========== LOAD SIMULATION =========="
vsim -voptargs=+acc -onfinish stop work.tb_nexa_sdram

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
    add wave -color yellow sim:/tb_nexa_sdram/clk
    add wave sim:/tb_nexa_sdram/rst_n
    add wave sim:/tb_nexa_sdram/init_done
    add wave sim:/tb_nexa_sdram/busy

    add wave -divider "AXI4 SLAVE"
    add wave sim:/tb_nexa_sdram/s_awvalid
    add wave sim:/tb_nexa_sdram/s_awready
    add wave -radix hexadecimal sim:/tb_nexa_sdram/s_awaddr
    add wave sim:/tb_nexa_sdram/s_wvalid
    add wave sim:/tb_nexa_sdram/s_wready
    add wave -radix hexadecimal sim:/tb_nexa_sdram/s_wdata
    add wave sim:/tb_nexa_sdram/s_bvalid
    add wave sim:/tb_nexa_sdram/s_arvalid
    add wave sim:/tb_nexa_sdram/s_arready
    add wave -radix hexadecimal sim:/tb_nexa_sdram/s_araddr
    add wave sim:/tb_nexa_sdram/s_rvalid
    add wave sim:/tb_nexa_sdram/s_rready
    add wave -radix hexadecimal sim:/tb_nexa_sdram/s_rdata

    add wave -divider "SDRAM PINS & FSM"
    add wave -radix unsigned sim:/tb_nexa_sdram/dut/st_q
    add wave sim:/tb_nexa_sdram/sd_cke
    add wave sim:/tb_nexa_sdram/sd_cs_n
    add wave sim:/tb_nexa_sdram/sd_ras_n
    add wave sim:/tb_nexa_sdram/sd_cas_n
    add wave sim:/tb_nexa_sdram/sd_we_n
    add wave -radix unsigned sim:/tb_nexa_sdram/sd_ba
    add wave -radix hexadecimal sim:/tb_nexa_sdram/sd_addr
    add wave -radix binary sim:/tb_nexa_sdram/sd_dqm
    add wave sim:/tb_nexa_sdram/sd_dq_oe
    add wave -radix hexadecimal sim:/tb_nexa_sdram/sd_dq_o
    add wave -radix hexadecimal sim:/tb_nexa_sdram/sd_dq_bus

    add wave -divider "TEST STATUS"
    add wave -radix unsigned sim:/tb_nexa_sdram/errors
}

echo "========== RUN SDRAM TEST =========="
run -all
if {[batch_mode] == 0} {
    wave zoom full
}
echo "========== SDRAM SIMULATION FINISHED =========="
