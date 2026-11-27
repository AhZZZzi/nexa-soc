# ==========================================================
# NEXA-SoC | BOOT ROM (AXI4-Lite) SIMULATION
# QuestaSim 2025.2
# Run from ip/nexa_boot_rom/sim (run_sim.sh does the cd).
# ROM image: ../tb/rom_pattern.hex
# To test the real firmware instead, change the vsim line to:
#   vsim -voptargs=+acc -onfinish stop -gROM_FILE="../../../soc/fw/boot/boot.hex" work.tb_nexa_boot_rom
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

vlog -reportprogress 300 -work work ../rtl/nexa_boot_rom_axil.v

# 3. Compile testbench
echo ""
echo "========== COMPILE TESTBENCH =========="

vlog -reportprogress 300 -work work ../tb/tb_nexa_boot_rom.v

# 4. Load testbench
#    -onfinish stop : keep the GUI/waveform open after $finish
echo ""
echo "========== LOAD SIMULATION =========="

vsim -voptargs=+acc -onfinish stop work.tb_nexa_boot_rom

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
add wave -color yellow sim:/tb_nexa_boot_rom/clk
add wave sim:/tb_nexa_boot_rom/resetn

# AXI4-LITE READ
add wave -divider "AXI READ"
add wave sim:/tb_nexa_boot_rom/arvalid
add wave sim:/tb_nexa_boot_rom/arready
add wave -radix hexadecimal sim:/tb_nexa_boot_rom/araddr
add wave sim:/tb_nexa_boot_rom/rvalid
add wave sim:/tb_nexa_boot_rom/rready
add wave -radix hexadecimal sim:/tb_nexa_boot_rom/rdata
add wave -radix binary      sim:/tb_nexa_boot_rom/rresp

# AXI4-LITE WRITE (always answered SLVERR)
add wave -divider "AXI WRITE"
add wave sim:/tb_nexa_boot_rom/awvalid
add wave sim:/tb_nexa_boot_rom/awready
add wave -radix hexadecimal sim:/tb_nexa_boot_rom/awaddr
add wave sim:/tb_nexa_boot_rom/wvalid
add wave sim:/tb_nexa_boot_rom/wready
add wave -radix hexadecimal sim:/tb_nexa_boot_rom/wdata
add wave -radix binary      sim:/tb_nexa_boot_rom/wstrb
add wave sim:/tb_nexa_boot_rom/bvalid
add wave sim:/tb_nexa_boot_rom/bready
add wave -radix binary      sim:/tb_nexa_boot_rom/bresp

# ROM INTERNAL
add wave -divider "ROM INTERNAL"
add wave sim:/tb_nexa_boot_rom/dut/ar_fire
add wave sim:/tb_nexa_boot_rom/dut/in_range
add wave sim:/tb_nexa_boot_rom/dut/rd_err
add wave -radix hexadecimal sim:/tb_nexa_boot_rom/dut/rd_mem

# TEST STATUS
add wave -divider "TEST STATUS"
add wave -radix unsigned sim:/tb_nexa_boot_rom/err_cnt
add wave -radix unsigned sim:/tb_nexa_boot_rom/rd_total
add wave -radix unsigned sim:/tb_nexa_boot_rom/wr_total
add wave -radix unsigned sim:/tb_nexa_boot_rom/ar_cnt
add wave -radix unsigned sim:/tb_nexa_boot_rom/r_cnt

# 8. Restart simulation from time zero
echo ""
echo "========== RESTART SIMULATION =========="

restart -f

# 9. Run complete testbench
echo ""
echo "========== RUN FULL BOOT ROM TEST =========="

run -all

# 10. Display entire simulation timeline
wave zoom full

# 11. Finish
echo ""
echo "======================================"
echo "     BOOT ROM SIMULATION FINISHED"
echo "======================================"
echo "Look for 'TB RESULT: PASS' in the Transcript."
echo "Waveform is ready for inspection."
