#------------------------------------------------------------------------------
#  NEXA-SoC | UAV AI System-on-Chip
#------------------------------------------------------------------------------
#  File        : run_sim.do
#  Module      : tb_nexa_debug
#  Description : Questa script: compile, load and run the Debug Bridge testbench.
#  Notes       : - Run from ip/nexa_debug/sim (run_sim.sh does the cd):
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
vlog -reportprogress 300 -work work ../../nexa_common/rtl/nexa_cdc_sync.v
vlog -reportprogress 300 -work work ../rtl/nexa_debug.v

echo "========== COMPILE TESTBENCH =========="
vlog -reportprogress 300 -work work ../tb/tb_nexa_debug.v

echo "========== LOAD SIMULATION =========="
vsim -voptargs=+acc -onfinish stop work.tb_nexa_debug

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
    add wave -color yellow sim:/tb_nexa_debug/clk
    add wave sim:/tb_nexa_debug/rst_n

    add wave -divider "UART PINS"
    add wave sim:/tb_nexa_debug/rxd
    add wave sim:/tb_nexa_debug/txd
    add wave sim:/tb_nexa_debug/dut/rx_vld_q
    add wave -radix hexadecimal sim:/tb_nexa_debug/dut/rx_sh_q

    add wave -divider "DEBUG FSM & CPU CTL"
    add wave -radix unsigned sim:/tb_nexa_debug/dut/st_q
    add wave -radix hexadecimal sim:/tb_nexa_debug/dut/op_q
    add wave sim:/tb_nexa_debug/busy
    add wave sim:/tb_nexa_debug/cpu_halt_req
    add wave sim:/tb_nexa_debug/sys_rst_req

    add wave -divider "AXI4 MASTER"
    add wave sim:/tb_nexa_debug/m_awvalid
    add wave sim:/tb_nexa_debug/m_awready
    add wave -radix hexadecimal sim:/tb_nexa_debug/m_awaddr
    add wave sim:/tb_nexa_debug/m_wvalid
    add wave -radix hexadecimal sim:/tb_nexa_debug/m_wdata
    add wave sim:/tb_nexa_debug/m_arvalid
    add wave sim:/tb_nexa_debug/m_arready
    add wave -radix hexadecimal sim:/tb_nexa_debug/m_araddr
    add wave -radix unsigned sim:/tb_nexa_debug/m_arlen
    add wave sim:/tb_nexa_debug/m_rvalid
    add wave sim:/tb_nexa_debug/m_rlast
    add wave -radix hexadecimal sim:/tb_nexa_debug/m_rdata

    add wave -divider "TEST STATUS"
    add wave -radix unsigned sim:/tb_nexa_debug/errors
}

echo "========== RUN DEBUG TEST =========="
run -all
if {[batch_mode] == 0} {
    wave zoom full
}
echo "========== DEBUG SIMULATION FINISHED =========="
