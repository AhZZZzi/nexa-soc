# ==============================================================================
#  NEXA-SoC | RC INPUT - EXTENDED TESTBENCH (tb_nexa_rc_ext)
#  QuestaSim (Tcl script). Run from ip/nexa_rc/sim:
#    GUI:     vsim -do run_sim_ext.do
#    console: vsim -c -do "do run_sim_ext.do; quit -f"
# ==============================================================================

file mkdir build
if {[file exists build/work_ext]} {
    vdel -lib build/work_ext -all
}
vlib build/work_ext

echo ""
echo "========== COMPILE RTL =========="
vlog -reportprogress 300 -work build/work_ext ../../nexa_common/rtl/nexa_cdc_sync.v
vlog -reportprogress 300 -work build/work_ext ../../nexa_bus/nexa_apb/rtl/nexa_apb_regif.v
vlog -reportprogress 300 -work build/work_ext ../rtl/nexa_rc_tick.v
vlog -reportprogress 300 -work build/work_ext ../rtl/nexa_rc_sbus.v
vlog -reportprogress 300 -work build/work_ext ../rtl/nexa_rc_ppm.v
vlog -reportprogress 300 -work build/work_ext ../rtl/nexa_apb_rc.v
vlog -reportprogress 300 -work build/work_ext ../rtl/nexa_rc_slot.v

echo ""
echo "========== COMPILE EXTENDED TESTBENCH =========="
vlog -reportprogress 300 -work build/work_ext ../tb/tb_nexa_rc_ext.v

echo ""
echo "========== RUN EXTENDED RC TEST =========="
vsim -quiet -onfinish stop build/work_ext.tb_nexa_rc_ext
run -all
echo ""
echo "Look for TB RESULT in the lines above."
