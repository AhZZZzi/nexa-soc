# ==========================================================
# NEXA-SoC | ISP (stream pre-processor) SIMULATION
# QuestaSim 2025.2
# Run from ip/nexa_isp/sim (run_sim.sh does the cd).
# DUT : ../rtl/nexa_isp_*.v (+ nexa_apb_regif.v, ram/fifo/mul/div from nexa_common)
# Other overrides: -gN_RANDOM=<n>  -gLB_AW=<n>  -gFIFO_AW=<n>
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

vlog -reportprogress 300 -work work ../../nexa_common/rtl/nexa_ram_sdp.v
vlog -reportprogress 300 -work work ../../nexa_common/rtl/nexa_sync_fifo.v
vlog -reportprogress 300 -work work ../../nexa_common/rtl/nexa_seq_mul.v
vlog -reportprogress 300 -work work ../../nexa_common/rtl/nexa_seq_div.v
vlog -reportprogress 300 -work work ../../nexa_bus/nexa_apb/rtl/nexa_apb_regif.v
vlog -reportprogress 300 -work work ../rtl/nexa_isp_unpack.v
vlog -reportprogress 300 -work work ../rtl/nexa_isp_gray.v
vlog -reportprogress 300 -work work ../rtl/nexa_isp_scale.v
vlog -reportprogress 300 -work work ../rtl/nexa_isp_pack.v
vlog -reportprogress 300 -work work ../rtl/nexa_isp_top.v

# 3. Compile testbench
echo ""
echo "========== COMPILE TESTBENCH =========="

vlog -reportprogress 300 -work work ../tb/tb_nexa_isp_top.v

# 4. Load testbench
#    -onfinish stop : keep the GUI/waveform open after $finish
echo ""
echo "========== LOAD SIMULATION =========="

vsim -voptargs=+acc -onfinish stop work.tb_nexa_isp_top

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

add wave -divider "CLOCK / RESET"
add wave -color yellow sim:/tb_nexa_isp_top/clk
add wave sim:/tb_nexa_isp_top/rst_n
add wave sim:/tb_nexa_isp_top/irq

add wave -divider "APB"
add wave sim:/tb_nexa_isp_top/psel
add wave sim:/tb_nexa_isp_top/penable
add wave sim:/tb_nexa_isp_top/pwrite
add wave -radix hexadecimal sim:/tb_nexa_isp_top/paddr
add wave -radix hexadecimal sim:/tb_nexa_isp_top/pwdata
add wave -radix hexadecimal sim:/tb_nexa_isp_top/prdata
add wave sim:/tb_nexa_isp_top/pslverr

add wave -divider "CAM0 (front) STREAM"
add wave sim:/tb_nexa_isp_top/s0_tvalid
add wave sim:/tb_nexa_isp_top/s0_tready
add wave -radix hexadecimal sim:/tb_nexa_isp_top/s0_tdata
add wave sim:/tb_nexa_isp_top/s0_tlast

add wave -divider "CAM1 (down) STREAM"
add wave sim:/tb_nexa_isp_top/s1_tvalid
add wave sim:/tb_nexa_isp_top/s1_tready
add wave -radix hexadecimal sim:/tb_nexa_isp_top/s1_tdata
add wave sim:/tb_nexa_isp_top/s1_tlast

add wave -divider "ISP CONTROL"
add wave -radix unsigned    sim:/tb_nexa_isp_top/dut/m_q
add wave sim:/tb_nexa_isp_top/dut/en_q
add wave sim:/tb_nexa_isp_top/dut/sel_q
add wave sim:/tb_nexa_isp_top/dut/cur_q
add wave -radix binary      sim:/tb_nexa_isp_top/dut/mid_q
add wave sim:/tb_nexa_isp_top/dut/ready_q
add wave sim:/tb_nexa_isp_top/dut/ok_q
add wave sim:/tb_nexa_isp_top/dut/done_q
add wave sim:/tb_nexa_isp_top/dut/cfgerr_q
add wave sim:/tb_nexa_isp_top/dut/short_q
add wave -radix unsigned    sim:/tb_nexa_isp_top/dut/frames_q
add wave -radix unsigned    sim:/tb_nexa_isp_top/dut/fifo_count
add wave -radix unsigned    sim:/tb_nexa_isp_top/dut/inflight_q

add wave -divider "OUTPUT STREAM (to DMA)"
add wave sim:/tb_nexa_isp_top/m_tvalid
add wave sim:/tb_nexa_isp_top/m_tready
add wave -radix hexadecimal sim:/tb_nexa_isp_top/m_tdata
add wave sim:/tb_nexa_isp_top/m_tlast

add wave -divider "TEST STATUS"
add wave -radix unsigned sim:/tb_nexa_isp_top/errors
add wave -radix unsigned sim:/tb_nexa_isp_top/got_n
add wave -radix unsigned sim:/tb_nexa_isp_top/exp_nw
add wave -radix unsigned sim:/tb_nexa_isp_top/rdy_pct

# 8. Restart simulation from time zero
echo ""
echo "========== RESTART SIMULATION =========="

restart -f

# 9. Run complete testbench
echo ""
echo "========== RUN FULL ISP TEST =========="

run -all

# 10. Display entire simulation timeline
wave zoom full

# 11. Finish
echo ""
echo "======================================"
echo "        ISP SIMULATION FINISHED"
echo "======================================"
echo "Look for 'TB RESULT: PASS' in the Transcript."
echo "Waveform is ready for inspection."