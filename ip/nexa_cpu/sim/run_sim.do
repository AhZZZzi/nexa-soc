# ==========================================================
# NEXA-SoC | CPU (PicoRV32 wrapper) SIMULATION
# QuestaSim 2025.2
# Run from ip/nexa_cpu/sim (run_sim.sh does the cd).
# Firmware: ../tb/cpu_test.hex  (build: cd ../fw && make)
# ==========================================================

onerror {
    echo ""
    echo "========== SIMULATION ERROR =========="
    echo "Check the Transcript for details."
}

# 1. Clean previous work library
if {[file exists work]} {
    vdel -lib work -all
}

vlib work

# 2. Compile RTL
echo ""
echo "========== COMPILE RTL =========="

vlog -reportprogress 300 -work work ../third_party/picorv32/picorv32.v
vlog -reportprogress 300 -work work +incdir+../../nexa_common/rtl ../rtl/nexa_cpu_top.v

# 3. Compile testbench
echo ""
echo "========== COMPILE TESTBENCH =========="

vlog -reportprogress 300 -work work +incdir+../../nexa_common/rtl ../tb/tb_nexa_cpu_top.v

# 4. Load testbench
#    -onfinish stop : keep the GUI/waveform open after $finish
#    to run without wait states:  add  -gRANDOM_WAIT=0
echo ""
echo "========== LOAD SIMULATION =========="

vsim -voptargs=+acc -onfinish stop work.tb_nexa_cpu_top

# 5. Open waveform windows
view wave
view structure
view signals

# 6. Clear old waveform signals
delete wave *

# 7. Configure waveform
configure wave -namecolwidth 240
configure wave -valuecolwidth 110
configure wave -timelineunits ns
configure wave -gridperiod 100

# CLOCK / RESET
add wave -divider "CLOCK / RESET"
add wave -color yellow sim:/tb_nexa_cpu_top/clk
add wave sim:/tb_nexa_cpu_top/rst_n

# CPU STATUS
add wave -divider "CPU STATUS"
add wave -color red sim:/tb_nexa_cpu_top/trap
add wave -color orange sim:/tb_nexa_cpu_top/bus_err
add wave -radix hexadecimal sim:/tb_nexa_cpu_top/dut/u_core/picorv32_core/reg_pc
add wave -radix unsigned    sim:/tb_nexa_cpu_top/dut/u_core/picorv32_core/cpu_state

# AXI READ (instruction fetch + data load)
add wave -divider "AXI READ"
add wave sim:/tb_nexa_cpu_top/m_arvalid
add wave sim:/tb_nexa_cpu_top/m_arready
add wave -radix hexadecimal sim:/tb_nexa_cpu_top/m_araddr
add wave sim:/tb_nexa_cpu_top/m_rvalid
add wave sim:/tb_nexa_cpu_top/m_rready
add wave -radix hexadecimal sim:/tb_nexa_cpu_top/m_rdata
add wave -radix binary      sim:/tb_nexa_cpu_top/m_rresp

# AXI WRITE
add wave -divider "AXI WRITE"
add wave sim:/tb_nexa_cpu_top/m_awvalid
add wave sim:/tb_nexa_cpu_top/m_awready
add wave -radix hexadecimal sim:/tb_nexa_cpu_top/m_awaddr
add wave sim:/tb_nexa_cpu_top/m_wvalid
add wave sim:/tb_nexa_cpu_top/m_wready
add wave -radix hexadecimal sim:/tb_nexa_cpu_top/m_wdata
add wave -radix binary      sim:/tb_nexa_cpu_top/m_wstrb
add wave sim:/tb_nexa_cpu_top/m_bvalid
add wave sim:/tb_nexa_cpu_top/m_bready
add wave -radix binary      sim:/tb_nexa_cpu_top/m_bresp

# TEST STATUS
add wave -divider "TEST STATUS"
add wave -radix hexadecimal sim:/tb_nexa_cpu_top/result
add wave -radix unsigned    sim:/tb_nexa_cpu_top/stage
add wave -radix unsigned    sim:/tb_nexa_cpu_top/cyc
add wave -radix unsigned    sim:/tb_nexa_cpu_top/chk_err
add wave -radix unsigned    sim:/tb_nexa_cpu_top/model_err_cnt
add wave -radix unsigned    sim:/tb_nexa_cpu_top/bus_err_cnt

# 8. Restart simulation from time zero
echo ""
echo "========== RESTART SIMULATION =========="

restart -f

# 9. Run complete testbench
echo ""
echo "========== RUN FULL CPU TEST =========="

run -all

# 10. Display entire simulation timeline
wave zoom full

# 11. Finish
echo ""
echo "======================================"
echo "        CPU SIMULATION FINISHED"
echo "======================================"
echo "Look for 'TB RESULT: PASS' in the Transcript."
echo "Waveform is ready for inspection."
