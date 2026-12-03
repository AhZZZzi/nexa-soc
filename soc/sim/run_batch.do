if {[file exists work]} { vdel -lib work -all }
vlib work
vlog -sv -work work -f soc/nexa_soc_tb.f
foreach {t e} {test_bus 6 test_cam 0 test_cam1 0 test_cam_dma 0 test_isp 0 test_npu 0 test_timer_plic 0} {
    puts "=== $t"
    vsim -onfinish stop -gFW_HEX=soc/fw/build/$t.hex -gEXPECTED_BUS_ERR=$e -gTIMEOUT_CYCLES=3000000 work.tb_nexa_soc_min
    run -all
    quit -sim
}
quit -f