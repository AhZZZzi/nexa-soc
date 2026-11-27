# ==========================================================
# NEXA-SoC | DMA (AXI4 master + AXI4 register slave) SIMULATION
# QuestaSim 2025.2
# Run from ip/nexa_dma/sim (run_sim.sh does the cd).
# DUT : ../rtl/nexa_dma.v  (+ nexa_axi_regif.v from the bus IP)
# To test another burst size, change the vsim line to:
#   vsim -voptargs=+acc -onfinish stop -gMAX_BEATS=4 work.tb_nexa_dma
# Other overrides: -gSEED=<n>  -gN_RANDOM=<n>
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

vlog -reportprogress 300 -work work ../../nexa_bus/nexa_axi/rtl/nexa_axi_regif.v
vlog -reportprogress 300 -work work ../rtl/nexa_dma.v

# 3. Compile testbench
echo ""
echo "========== COMPILE TESTBENCH =========="

vlog -reportprogress 300 -work work ../tb/tb_nexa_dma.v

# 4. Load testbench
#    -onfinish stop : keep the GUI/waveform open after $finish
echo ""
echo "========== LOAD SIMULATION =========="

vsim -voptargs=+acc -onfinish stop work.tb_nexa_dma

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
add wave -color yellow sim:/tb_nexa_dma/clk
add wave sim:/tb_nexa_dma/rst_n
add wave sim:/tb_nexa_dma/irq_o

# REGISTER PORT (CPU side, AXI4 slave)
add wave -divider "CFG WRITE"
add wave sim:/tb_nexa_dma/c_awvalid
add wave sim:/tb_nexa_dma/c_awready
add wave -radix hexadecimal sim:/tb_nexa_dma/c_awaddr
add wave sim:/tb_nexa_dma/c_wvalid
add wave sim:/tb_nexa_dma/c_wready
add wave -radix hexadecimal sim:/tb_nexa_dma/c_wdata
add wave sim:/tb_nexa_dma/c_bvalid
add wave -radix binary      sim:/tb_nexa_dma/c_bresp

add wave -divider "CFG READ"
add wave sim:/tb_nexa_dma/c_arvalid
add wave sim:/tb_nexa_dma/c_arready
add wave -radix hexadecimal sim:/tb_nexa_dma/c_araddr
add wave sim:/tb_nexa_dma/c_rvalid
add wave -radix hexadecimal sim:/tb_nexa_dma/c_rdata
add wave -radix binary      sim:/tb_nexa_dma/c_rresp

# DMA ENGINE
add wave -divider "DMA ENGINE"
add wave -radix unsigned    sim:/tb_nexa_dma/dut/state_q
add wave sim:/tb_nexa_dma/dut/busy_q
add wave sim:/tb_nexa_dma/dut/done_q
add wave sim:/tb_nexa_dma/dut/err_q
add wave sim:/tb_nexa_dma/dut/irq_en_q
add wave -radix hexadecimal sim:/tb_nexa_dma/dut/src_q
add wave -radix hexadecimal sim:/tb_nexa_dma/dut/dst_q
add wave -radix unsigned    sim:/tb_nexa_dma/dut/len_q
add wave -radix hexadecimal sim:/tb_nexa_dma/dut/cur_src_q
add wave -radix hexadecimal sim:/tb_nexa_dma/dut/cur_dst_q
add wave -radix unsigned    sim:/tb_nexa_dma/dut/rem_q
add wave -radix unsigned    sim:/tb_nexa_dma/dut/beats_q
add wave -radix unsigned    sim:/tb_nexa_dma/dut/cnt_q
add wave -radix unsigned    sim:/tb_nexa_dma/dut/wcnt_q

# AXI4 MASTER READ (DMA -> memory)
add wave -divider "AXI READ"
add wave sim:/tb_nexa_dma/m_arvalid
add wave sim:/tb_nexa_dma/m_arready
add wave -radix hexadecimal sim:/tb_nexa_dma/m_araddr
add wave -radix unsigned    sim:/tb_nexa_dma/m_arlen
add wave sim:/tb_nexa_dma/m_rvalid
add wave sim:/tb_nexa_dma/m_rready
add wave -radix hexadecimal sim:/tb_nexa_dma/m_rdata
add wave -radix binary      sim:/tb_nexa_dma/m_rresp
add wave sim:/tb_nexa_dma/m_rlast

# AXI4 MASTER WRITE (DMA -> memory)
add wave -divider "AXI WRITE"
add wave sim:/tb_nexa_dma/m_awvalid
add wave sim:/tb_nexa_dma/m_awready
add wave -radix hexadecimal sim:/tb_nexa_dma/m_awaddr
add wave -radix unsigned    sim:/tb_nexa_dma/m_awlen
add wave sim:/tb_nexa_dma/m_wvalid
add wave sim:/tb_nexa_dma/m_wready
add wave -radix hexadecimal sim:/tb_nexa_dma/m_wdata
add wave sim:/tb_nexa_dma/m_wlast
add wave sim:/tb_nexa_dma/m_bvalid
add wave sim:/tb_nexa_dma/m_bready
add wave -radix binary      sim:/tb_nexa_dma/m_bresp

# TEST STATUS
add wave -divider "TEST STATUS"
add wave -radix unsigned sim:/tb_nexa_dma/errors
add wave -radix unsigned sim:/tb_nexa_dma/stall_pct
add wave -radix unsigned sim:/tb_nexa_dma/rd_bursts
add wave -radix unsigned sim:/tb_nexa_dma/wr_bursts
add wave -radix unsigned sim:/tb_nexa_dma/rd_beats
add wave -radix unsigned sim:/tb_nexa_dma/wr_beats

# 8. Restart simulation from time zero
echo ""
echo "========== RESTART SIMULATION =========="

restart -f

# 9. Run complete testbench
echo ""
echo "========== RUN FULL DMA TEST =========="

run -all

# 10. Display entire simulation timeline
wave zoom full

# 11. Finish
echo ""
echo "======================================"
echo "        DMA SIMULATION FINISHED"
echo "======================================"
echo "Look for 'TB RESULT: PASS' in the Transcript."
echo "Waveform is ready for inspection."