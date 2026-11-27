if {[file exists work]} { vdel -lib work -all }
vlib work
vlog -sv -work work -f soc/nexa_soc_tb.f
vsim -onfinish stop -gFW_HEX=soc/fw/build/test_npu.hex -gEXPECTED_BUS_ERR=0 -gTIMEOUT_CYCLES=5000000 work.tb_nexa_soc_min
run -all
quit -f