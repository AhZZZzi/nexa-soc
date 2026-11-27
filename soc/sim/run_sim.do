
# ==========================================
# NEXA-SoC - QuestaSim Simulation
# ==========================================

# 1. Clean previous compilation
if {[file exists work]} {
    vdel -lib work -all
}

vlib work
vmap work work

# 2. Compile RTL and Testbench
puts "=========================================="
puts "Compiling NEXA-SoC RTL and Testbench"
puts "=========================================="

vlog -sv -work work -f soc/nexa_soc_tb.f

# 3. Start simulation
# test_bus
vsim -voptargs=+acc -onfinish stop -gFW_HEX=soc/fw/build/test_bus.hex -gEXPECTED_BUS_ERR=4 work.tb_nexa_soc_min
# test_cam (comment dòng trên, bỏ comment dòng dưới)
# vsim -voptargs=+acc -onfinish stop -gFW_HEX=soc/fw/build/test_cam.hex -gEXPECTED_BUS_ERR=0 work.tb_nexa_soc_min

# 4. Open waveform windows
view wave
view structure
view signals

# 5. System Signals
add wave -divider "System Signals"

add wave sim:/tb_nexa_soc_min/clk
add wave sim:/tb_nexa_soc_min/rst_ext_n
add wave sim:/tb_nexa_soc_min/trap
add wave sim:/tb_nexa_soc_min/bus_err
add wave sim:/tb_nexa_soc_min/err_cnt
add wave sim:/tb_nexa_soc_min/result

# 6. CPU Signals
add wave -divider "CPU"

add wave sim:/tb_nexa_soc_min/dut/u_cpu/*

# 7. AXI Bus
add wave -divider "AXI Bus"

add wave sim:/tb_nexa_soc_min/dut/*axi*

# 8. APB Bus
add wave -divider "APB Bus"

add wave sim:/tb_nexa_soc_min/dut/*apb*

# 9. Memory Signals
add wave -divider "Memory"

add wave sim:/tb_nexa_soc_min/dut/*mem*

# 10. Run Simulation
run -all

# 11. Display Complete Waveform
wave zoom full

puts "=========================================="
puts "NEXA-SoC Simulation Finished"
puts "=========================================="
