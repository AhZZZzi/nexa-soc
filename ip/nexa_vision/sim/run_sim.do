#------------------------------------------------------------------------------
#  NEXA-SoC | UAV AI System-on-Chip
#------------------------------------------------------------------------------
#  File        : run_sim.do
#  Module      : tb_nexa_vision
#  Description : Questa script: compile, load and run the Vision Acc testbench.
#  Version     : 2.0
#  Notes       : - Run from ip/nexa_vision/sim (run_sim.sh does the cd):
#                    do run_sim.do
#                - Look for 'TB RESULT: PASS' in the Transcript.
#------------------------------------------------------------------------------

onerror {
    echo "========== SIMULATION ERROR =========="
    echo "Check the Transcript for details."
}

# 1. Clean previous work library
if {[file exists work]} {
    vdel -lib work -all
}
vlib work

# 2. Compile RTL (dependencies first)
echo "========== COMPILE RTL =========="
set INC +incdir+../../nexa_common/rtl
set SRC {
    ../../nexa_common/rtl/nexa_ram_sdp.v
    ../../nexa_common/rtl/nexa_seq_mul.v
    ../../nexa_common/rtl/nexa_seq_div.v
    ../../nexa_bus/nexa_axi/rtl/nexa_axi_regif.v
    ../rtl/nexa_vision_axi_m.v
    ../rtl/nexa_vision_flow.v
    ../rtl/nexa_vision_marker.v
    ../rtl/nexa_vision_top.v
}
foreach f $SRC {
    vlog -reportprogress 300 -work work $INC $f
}

# 3. Compile testbench
echo "========== COMPILE TESTBENCH =========="
vlog -reportprogress 300 -work work $INC ../tb/tb_nexa_vision.v

# 4. Load testbench (-onfinish stop keeps the GUI open after $finish)
echo "========== LOAD SIMULATION =========="
vsim -voptargs=+acc -onfinish stop work.tb_nexa_vision

# 5. Waveform
if {[batch_mode] == 0} {
    view wave
    configure wave -namecolwidth 240
    configure wave -valuecolwidth 110
    configure wave -timelineunits ns

    add wave -divider "CLOCK / RESET"
    add wave -color yellow sim:/tb_nexa_vision/clk
    add wave sim:/tb_nexa_vision/rst_n

    add wave -divider "VISION CTRL / STATUS"
    add wave -radix unsigned sim:/tb_nexa_vision/dut/state_q
    add wave -radix unsigned sim:/tb_nexa_vision/dut/mode_q
    add wave sim:/tb_nexa_vision/dut/busy_w
    add wave sim:/tb_nexa_vision/dut/done_q
    add wave -color red sim:/tb_nexa_vision/dut/err_q
    add wave sim:/tb_nexa_vision/irq

    add wave -divider "AXI MASTER READ"
    add wave sim:/tb_nexa_vision/m_arvalid
    add wave sim:/tb_nexa_vision/m_arready
    add wave -radix hexadecimal sim:/tb_nexa_vision/m_araddr
    add wave -radix unsigned sim:/tb_nexa_vision/m_arlen
    add wave sim:/tb_nexa_vision/m_rvalid
    add wave sim:/tb_nexa_vision/m_rready
    add wave -radix hexadecimal sim:/tb_nexa_vision/m_rdata

    add wave -divider "FLOW & MARKER RESULTS"
    add wave -radix decimal sim:/tb_nexa_vision/dut/flow_dx
    add wave -radix decimal sim:/tb_nexa_vision/dut/flow_dy
    add wave -radix hexadecimal sim:/tb_nexa_vision/dut/flow_dx_sub
    add wave -radix hexadecimal sim:/tb_nexa_vision/dut/flow_dy_sub
    add wave -radix unsigned sim:/tb_nexa_vision/dut/flow_min_sad
    add wave sim:/tb_nexa_vision/dut/marker_found_w
    add wave -radix unsigned sim:/tb_nexa_vision/dut/marker_area
    add wave -radix unsigned sim:/tb_nexa_vision/dut/marker_cx
    add wave -radix unsigned sim:/tb_nexa_vision/dut/marker_cy

    add wave -divider "TEST STATUS"
    add wave -radix unsigned sim:/tb_nexa_vision/errors
}

# 6. Run
echo "========== RUN VISION TEST =========="
run -all
if {[batch_mode] == 0} {
    wave zoom full
}
echo "========== VISION SIMULATION FINISHED =========="
