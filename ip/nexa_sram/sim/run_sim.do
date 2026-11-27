
# ==========================================================
# NEXA-SoC | SRAM BOOT.HEX SIMULATION
# QuestaSim 2025.2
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

vlog -reportprogress 300 -work work ../rtl/nexa_mem_1rw.v

# 3. Compile testbench
echo ""
echo "========== COMPILE TESTBENCH =========="

vlog -reportprogress 300 -work work ../tb/tb_nexa_axi_sram.v

# 4. Load testbench
echo ""
echo "========== LOAD SIMULATION =========="

vsim -voptargs=+acc work.tb_nexa_sram

# 5. Open waveform windows
view wave
view structure
view signals

# 6. Clear old waveform signals
delete wave *

# 7. Configure waveform
configure wave -namecolwidth 220
configure wave -valuecolwidth 110
configure wave -timelineunits ns
configure wave -gridperiod 100

# CLOCK
add wave -divider "CLOCK"
add wave -color yellow sim:/tb_nexa_sram/clk

# SRAM CONTROL
add wave -divider "SRAM CONTROL"
add wave sim:/tb_nexa_sram/en
add wave -radix binary sim:/tb_nexa_sram/we

# SRAM INTERFACE
add wave -divider "SRAM INTERFACE"
add wave -radix unsigned sim:/tb_nexa_sram/addr
add wave -radix hexadecimal sim:/tb_nexa_sram/wdata
add wave -radix hexadecimal sim:/tb_nexa_sram/rdata
add wave -radix hexadecimal sim:/tb_nexa_sram/read_data

# TEST STATUS
add wave -divider "TEST STATUS"
add wave -radix unsigned sim:/tb_nexa_sram/i
add wave -radix unsigned sim:/tb_nexa_sram/boot_words
add wave -radix unsigned sim:/tb_nexa_sram/errors

# SRAM INTERNAL
add wave -divider "SRAM INTERNAL"
add wave -radix unsigned sim:/tb_nexa_sram/dut/raddr_q

# 8. Restart simulation from time zero
echo ""
echo "========== RESTART SIMULATION =========="

restart -f

# 9. Run complete testbench
echo ""
echo "========== RUN FULL SRAM TEST =========="

run -all

# 10. Display entire simulation timeline
wave zoom full

# 11. Finish
echo ""
echo "======================================"
echo "       SRAM SIMULATION FINISHED"
echo "======================================"
echo "Check TEST STATUS and Transcript."
echo "Waveform is ready for inspection."
