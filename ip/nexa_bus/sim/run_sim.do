# ==========================================================
# NEXA-SoC | AXI crossbar SIMULATION - QuestaSim 2025.2
# Run from ip/nexa_bus/sim (run_sim.sh does the cd).
# DUT : ../nexa_axi/rtl/nexa_axi_xbar.v (+ nexa_axi_err_slave.v)
# Tables (slaves, masters, CONN) come from nexa_common/rtl/nexa_addr_map.vh
# Other overrides: -gN_RANDOM=<n>  -gCHECK_GOLDEN=0
# ==========================================================

onerror {
    echo ""
    echo "========== SIMULATION ERROR =========="
    echo "Check the Transcript for details."
}

if {[file exists work]} {
    vdel -lib work -all
}
vlib work

echo ""
echo "========== COMPILE RTL =========="
vlog -reportprogress 300 -work work +incdir+../../nexa_common/rtl ../nexa_axi/rtl/nexa_axi_err_slave.v
vlog -reportprogress 300 -work work +incdir+../../nexa_common/rtl ../nexa_axi/rtl/nexa_axi_xbar.v

echo ""
echo "========== COMPILE TESTBENCH =========="
vlog -reportprogress 300 -work work +incdir+../../nexa_common/rtl ../tb/tb_nexa_axi_xbar.v

echo ""
echo "========== LOAD SIMULATION =========="
vsim -voptargs=+acc -onfinish stop work.tb_nexa_axi_xbar

view wave
view structure
view signals
delete wave *

configure wave -namecolwidth 240
configure wave -valuecolwidth 110
configure wave -timelineunits ns

add wave -divider "CLOCK / RESET"
add wave -color yellow sim:/tb_nexa_axi_xbar/clk
add wave sim:/tb_nexa_axi_xbar/rst_n

add wave -divider "MASTER SIDE (bit m = master m)"
add wave -radix binary sim:/tb_nexa_axi_xbar/s_awvalid
add wave -radix binary sim:/tb_nexa_axi_xbar/s_awready
add wave -radix binary sim:/tb_nexa_axi_xbar/s_wvalid
add wave -radix binary sim:/tb_nexa_axi_xbar/s_wready
add wave -radix binary sim:/tb_nexa_axi_xbar/s_bvalid
add wave -radix binary sim:/tb_nexa_axi_xbar/s_bready
add wave -radix binary sim:/tb_nexa_axi_xbar/s_arvalid
add wave -radix binary sim:/tb_nexa_axi_xbar/s_arready
add wave -radix binary sim:/tb_nexa_axi_xbar/s_rvalid
add wave -radix binary sim:/tb_nexa_axi_xbar/s_rready
add wave -radix hexadecimal sim:/tb_nexa_axi_xbar/s_awaddr
add wave -radix hexadecimal sim:/tb_nexa_axi_xbar/s_araddr
add wave -radix binary sim:/tb_nexa_axi_xbar/s_bresp
add wave -radix binary sim:/tb_nexa_axi_xbar/s_rresp

add wave -divider "SLAVE SIDE (bit s = slave s)"
add wave -radix binary sim:/tb_nexa_axi_xbar/m_awvalid
add wave -radix binary sim:/tb_nexa_axi_xbar/m_awready
add wave -radix binary sim:/tb_nexa_axi_xbar/m_wvalid
add wave -radix binary sim:/tb_nexa_axi_xbar/m_wready
add wave -radix binary sim:/tb_nexa_axi_xbar/m_bvalid
add wave -radix binary sim:/tb_nexa_axi_xbar/m_bready
add wave -radix binary sim:/tb_nexa_axi_xbar/m_arvalid
add wave -radix binary sim:/tb_nexa_axi_xbar/m_arready
add wave -radix binary sim:/tb_nexa_axi_xbar/m_rvalid
add wave -radix binary sim:/tb_nexa_axi_xbar/m_rready

add wave -divider "XBAR STATE"
add wave -radix binary sim:/tb_nexa_axi_xbar/dut/wr_busy
add wave -radix binary sim:/tb_nexa_axi_xbar/dut/wr_own
add wave -radix binary sim:/tb_nexa_axi_xbar/dut/rd_busy
add wave -radix binary sim:/tb_nexa_axi_xbar/dut/rd_own

add wave -divider "TEST STATUS"
add wave -radix unsigned sim:/tb_nexa_axi_xbar/errors
add wave -radix unsigned sim:/tb_nexa_axi_xbar/prog_mode

echo ""
echo "========== RESTART SIMULATION =========="
restart -f

echo ""
echo "========== RUN FULL XBAR TEST =========="
run -all
wave zoom full

echo ""
echo "======================================"
echo "       XBAR SIMULATION FINISHED"
echo "======================================"
echo "Look for 'TB RESULT: PASS' in the Transcript."