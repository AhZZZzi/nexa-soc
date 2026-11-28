# NEXA-SoC | ISP simulation - QuestaSim. Run from the nexa/ root:
#   vsim -c -do ip/nexa_isp/sim/run_isp.do
if {[file exists work]} { vdel -lib work -all }
vlib work
vlog -work work -f ip/nexa_isp/nexa_isp.f
vlog -work work ip/nexa_bus/nexa_apb/rtl/nexa_apb_regif.v
vlog -work work ip/nexa_isp/tb/tb_nexa_isp_top.v
vsim -onfinish stop work.tb_nexa_isp_top
run -all
quit -f