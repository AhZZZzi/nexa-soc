# ==========================================================
# NEXA-SoC | Camera IF SIMULATION (QuestaSim)
# Run from ip/nexa_cam/sim (run_sim.sh does the cd).
# Other frame sizes: vsim ... -gW=10 -gH=7 work.tb_nexa_cam_if
# (W*H/4 must stay <= 64 words)
# ==========================================================
onerror {
    echo ""
    echo "========== SIMULATION ERROR =========="
}

if {[file exists work]} { vdel -lib work -all }
vlib work

# Looks for a source file in several folders (the common IPs live in
# nexa_common / nexa_bus when the whole project is present, or next to
# the RTL when only this folder was unpacked).
proc find_src {name dirs} {
    foreach d $dirs {
        if {[file exists $d/$name]} { return $d/$name }
    }
    error "$name not found in: $dirs"
}

echo "========== COMPILE RTL =========="
vlog -reportprogress 300 -work work [find_src nexa_cdc_sync.v   {../../nexa_common/rtl ../rtl}]
vlog -reportprogress 300 -work work [find_src nexa_async_fifo.v {../../nexa_common/rtl ../rtl}]
vlog -reportprogress 300 -work work [find_src nexa_axi_regif.v  {../../nexa_bus/nexa_axi/rtl ../../nexa_bus/axi/rtl ../rtl}]
vlog -reportprogress 300 -work work ../rtl/nexa_dvp_rx.v
vlog -reportprogress 300 -work work ../rtl/nexa_dvp_gen.v
vlog -reportprogress 300 -work work ../rtl/nexa_cam_if.v

echo "========== COMPILE TESTBENCH =========="
vlog -reportprogress 300 -work work ../tb/tb_nexa_cam_if.v

echo "========== LOAD SIMULATION =========="
vsim -voptargs=+acc -onfinish stop work.tb_nexa_cam_if

view wave
delete wave *
configure wave -namecolwidth 240
configure wave -valuecolwidth 110
configure wave -timelineunits ns

add wave -divider "CLOCK / RESET"
add wave -color yellow sim:/tb_nexa_cam_if/clk
add wave -color yellow sim:/tb_nexa_cam_if/pclk
add wave sim:/tb_nexa_cam_if/rst_n
add wave sim:/tb_nexa_cam_if/irq

add wave -divider "DVP (camera model)"
add wave sim:/tb_nexa_cam_if/vsync
add wave sim:/tb_nexa_cam_if/href
add wave -radix hexadecimal sim:/tb_nexa_cam_if/pdata

add wave -divider "DVP RX (pclk)"
add wave sim:/tb_nexa_cam_if/dut/u_rx/run_q
add wave sim:/tb_nexa_cam_if/dut/u_rx/busy_o
add wave -radix hexadecimal sim:/tb_nexa_cam_if/dut/u_rx/wr_data_o
add wave sim:/tb_nexa_cam_if/dut/u_rx/wr_valid_o
add wave sim:/tb_nexa_cam_if/dut/u_rx/wr_last_o
add wave -radix unsigned sim:/tb_nexa_cam_if/dut/u_rx/last_pix_o

add wave -divider "FIFO / STREAM (clk)"
add wave sim:/tb_nexa_cam_if/dut/u_fifo/full_o
add wave sim:/tb_nexa_cam_if/dut/fifo_vld
add wave -radix hexadecimal sim:/tb_nexa_cam_if/str_tdata
add wave sim:/tb_nexa_cam_if/str_tvalid
add wave sim:/tb_nexa_cam_if/str_tready
add wave sim:/tb_nexa_cam_if/str_tlast

add wave -divider "CSR"
add wave sim:/tb_nexa_cam_if/dut/en_q
add wave sim:/tb_nexa_cam_if/dut/cont_q
add wave sim:/tb_nexa_cam_if/dut/src_q
add wave sim:/tb_nexa_cam_if/dut/done_q
add wave sim:/tb_nexa_cam_if/dut/ovf_q
add wave sim:/tb_nexa_cam_if/dut/size_err_q
add wave -radix unsigned sim:/tb_nexa_cam_if/dut/fcnt_q

add wave -divider "TEST STATUS"
add wave -radix unsigned sim:/tb_nexa_cam_if/errors
add wave -radix unsigned sim:/tb_nexa_cam_if/str_frames

restart -f
echo "========== RUN =========="
run -all
wave zoom full
echo "Look for 'TB RESULT: PASS' in the Transcript."