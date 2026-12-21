# ==============================================================================
#  NEXA-SoC | RC INPUT (SBUS / PPM) SIMULATION - unit testbench
#  QuestaSim 2025.2 | Run from ip/nexa_rc/sim
# ==============================================================================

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
vlog -reportprogress 300 -work work ../../nexa_common/rtl/nexa_cdc_sync.v
vlog -reportprogress 300 -work work ../../nexa_bus/nexa_apb/rtl/nexa_apb_regif.v
vlog -reportprogress 300 -work work ../rtl/nexa_rc_tick.v
vlog -reportprogress 300 -work work ../rtl/nexa_rc_sbus.v
vlog -reportprogress 300 -work work ../rtl/nexa_rc_ppm.v
vlog -reportprogress 300 -work work ../rtl/nexa_apb_rc.v
vlog -reportprogress 300 -work work ../rtl/nexa_rc_slot.v

echo ""
echo "========== COMPILE TESTBENCH =========="
vlog -reportprogress 300 -work work ../tb/tb_nexa_rc.v

echo ""
echo "========== LOAD SIMULATION =========="
if {[batch_mode] == 0} {
    vsim -voptargs=+acc -onfinish stop work.tb_nexa_rc

    view wave
    view structure
    view signals
    delete wave *

    configure wave -namecolwidth 240
    configure wave -valuecolwidth 110
    configure wave -timelineunits ns

    add wave -divider "CLOCK / RESET"
    add wave -color yellow sim:/tb_nexa_rc/clk
    add wave sim:/tb_nexa_rc/rst_n

    add wave -divider "APB BUS"
    add wave -radix binary      sim:/tb_nexa_rc/psel_v
    add wave sim:/tb_nexa_rc/penable
    add wave sim:/tb_nexa_rc/pwrite
    add wave -radix hexadecimal sim:/tb_nexa_rc/paddr
    add wave -radix hexadecimal sim:/tb_nexa_rc/pwdata
    add wave -radix hexadecimal sim:/tb_nexa_rc/prdata_a

    add wave -divider "DUT A (SBUS + PPM, default)"
    add wave sim:/tb_nexa_rc/rcp
    add wave sim:/tb_nexa_rc/dut_a/line_a
    add wave -radix unsigned sim:/tb_nexa_rc/dut_a/tmr_q
    add wave sim:/tb_nexa_rc/dut_a/g_sbus/u_sbus/byte_v_q
    add wave -radix hexadecimal sim:/tb_nexa_rc/dut_a/g_sbus/u_sbus/sh_q
    add wave -radix unsigned sim:/tb_nexa_rc/dut_a/g_sbus/u_sbus/fidx_q
    add wave sim:/tb_nexa_rc/dut_a/g_ppm/u_ppm/lock_q
    add wave -radix unsigned sim:/tb_nexa_rc/dut_a/g_ppm/u_ppm/pidx_q
    add wave sim:/tb_nexa_rc/dut_a/commit
    add wave sim:/tb_nexa_rc/a_valid
    add wave sim:/tb_nexa_rc/a_fs
    add wave sim:/tb_nexa_rc/a_frame
    add wave sim:/tb_nexa_rc/a_arm
    add wave sim:/tb_nexa_rc/a_thr
    add wave -radix hexadecimal sim:/tb_nexa_rc/a_data

    add wave -divider "DUT B (lean SBUS, 200 kbaud)"
    add wave sim:/tb_nexa_rc/b_valid
    add wave sim:/tb_nexa_rc/b_frame
    add wave -radix hexadecimal sim:/tb_nexa_rc/b_data

    add wave -divider "DUT C (PPM only)"
    add wave sim:/tb_nexa_rc/c_valid
    add wave sim:/tb_nexa_rc/c_frame
    add wave -radix hexadecimal sim:/tb_nexa_rc/c_data

    add wave -divider "TEST STATUS"
    add wave -radix unsigned sim:/tb_nexa_rc/nchk
    add wave -radix unsigned sim:/tb_nexa_rc/nerr
} else {
    vsim -onfinish stop work.tb_nexa_rc
}

echo ""
echo "========== RUN FULL RC TEST =========="
run -all
if {[batch_mode] == 0} {
    wave zoom full
}

echo ""
echo "======================================"
echo "    RC INPUT SIMULATION FINISHED"
echo "======================================"
echo "Look for 'TB RESULT: PASS' in the Transcript."
