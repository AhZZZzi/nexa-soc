if {[file exists work]} { vdel -lib work -all }
vlib work
vlog -sv -work work -f soc/nexa_soc_tb.f
foreach {t e d} {test_bus 6 0 test_cam 0 0 test_cam1 0 0 test_cam_dma 0 0 test_isp 0 0 test_npu 0 0 test_timer_plic 0 0 test_vision 0 0 test_periph 0 1 test_full_soc 0 1} {
    puts "=== $t"
    vsim -onfinish stop -gFW_HEX=soc/fw/build/$t.hex -gEXPECTED_BUS_ERR=$e -gDBG_CHECK=$d -gTIMEOUT_CYCLES=3000000 work.tb_nexa_soc_min
    run -all
    quit -sim
}
quit -f