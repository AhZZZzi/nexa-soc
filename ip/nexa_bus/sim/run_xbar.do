# NEXA-SoC | AXI crossbar simulation, batch. Run from the nexa/ root:
#   vsim -c -do ip/nexa_bus/sim/run_xbar.do
if {[file exists work]} { vdel -lib work -all }
vlib work
vlog -work work +incdir+ip/nexa_common/rtl ip/nexa_bus/nexa_axi/rtl/nexa_axi_err_slave.v
vlog -work work +incdir+ip/nexa_common/rtl ip/nexa_bus/nexa_axi/rtl/nexa_axi_xbar.v
vlog -work work +incdir+ip/nexa_common/rtl ip/nexa_bus/tb/tb_nexa_axi_xbar.v
vsim -onfinish stop work.tb_nexa_axi_xbar
run -all
quit -f