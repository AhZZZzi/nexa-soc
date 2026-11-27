# ==========================================================
# NEXA-SoC | Camera IF FULL SIMULATION (QuestaSim)
# Run from ip/nexa_cam/sim (run_full.sh does the cd).
# Testbench: ../tb/tb_nexa_cam_full.v  (self-checking, 12 tests)
# Other configurations: edit the vsim line below, e.g.
#   -gFMT=1                         Y from YUYV
#   -gFMT=2                         RAW16 / RGB565
#   -gVSYNC_BLANK_LEVEL=0 -gHREF_ACTIVE_LEVEL=0
#   -gFIFO_ADDR_W=4                 smaller FIFO
#   -gPCLK_HALF=5 -gCLK_HALF=10     pclk 100 MHz, clk 50 MHz
# ==========================================================

onerror {
    echo ""
    echo "========== SIMULATION ERROR =========="
    echo "Check the Transcript for details."
}

# Looks for a source file in several folders (the common IPs live in
# nexa_common / nexa_bus when the whole project is present, or next to
# the RTL when only this folder was unpacked).
proc find_src {name dirs} {
    foreach d $dirs {
        if {[file exists $d/$name]} { return $d/$name }
    }
    error "$name not found in: $dirs"
}

if {[file exists work]} { vdel -lib work -all }
vlib work

echo "========== COMPILE RTL =========="
vlog -reportprogress 300 -work work [find_src nexa_cdc_sync.v   {../../nexa_common/rtl ../rtl}]
vlog -reportprogress 300 -work work [find_src nexa_async_fifo.v {../../nexa_common/rtl ../rtl}]
vlog -reportprogress 300 -work work [find_src nexa_axi_regif.v  {../../nexa_bus/nexa_axi/rtl ../../nexa_bus/axi/rtl ../rtl}]
vlog -reportprogress 300 -work work ../rtl/nexa_dvp_rx.v
vlog -reportprogress 300 -work work ../rtl/nexa_cam_if.v

echo "========== COMPILE TESTBENCH =========="
vlog -reportprogress 300 -work work ../tb/tb_nexa_cam_full.v

echo "========== LOAD SIMULATION =========="
vsim -voptargs=+acc -onfinish stop work.tb_nexa_cam_full

view wave
delete wave *
configure wave -namecolwidth 260
configure wave -valuecolwidth 110
configure wave -timelineunits ns

# a wrong hierarchy name must not abort the script
proc aw {args} { catch { eval add wave $args }; return }

set T sim:/tb_nexa_cam_full
set D sim:/tb_nexa_cam_full/dut

add wave -divider "CLOCK / RESET"
aw -color yellow $T/clk
aw -color yellow $T/pclk
aw $T/rst_n
aw $T/irq

add wave -divider "DVP (camera model)"
aw $T/cam_vsync
aw $T/cam_href
aw -radix hexadecimal $T/cam_data
aw -radix decimal     $T/cam_line

add wave -divider "DVP RX (pclk)"
aw $D/u_rx/run_q
aw $D/u_rx/busy_o
aw -radix hexadecimal $D/u_rx/wr_data_o
aw $D/u_rx/wr_valid_o
aw $D/u_rx/wr_last_o
aw -radix unsigned    $D/u_rx/last_pix_o

add wave -divider "FIFO / STREAM (clk)"
aw $D/u_fifo/full_o
aw $D/fifo_vld
aw -radix hexadecimal $T/str_tdata
aw $T/str_tvalid
aw $T/str_tready
aw $T/str_tlast

add wave -divider "CSR"
aw $D/en_q
aw $D/cont_q
aw $D/src_q
aw $D/irq_en_q
aw $D/done_q
aw $D/ovf_q
aw $D/size_err_q
aw -radix unsigned $D/fcnt_q
aw -radix unsigned $D/exp_q

add wave -divider "AXI REGISTER PORT"
aw $T/s_awvalid
aw -radix hexadecimal $T/s_awaddr
aw -radix hexadecimal $T/s_wdata
aw $T/s_bvalid
aw -radix binary $T/s_bresp
aw $T/s_arvalid
aw -radix hexadecimal $T/s_araddr
aw $T/s_rvalid
aw -radix hexadecimal $T/s_rdata
aw -radix binary $T/s_rresp

add wave -divider "TEST STATUS"
aw -radix unsigned $T/errors
aw -radix unsigned $T/frames_sent
aw -radix unsigned $T/cap_frames
aw -radix unsigned $T/ew_n
aw -radix unsigned $T/ew_rd_cpu
aw -radix unsigned $T/ew_rd_str

restart -f
echo "========== RUN =========="
run -all
wave zoom full
echo "Look for 'TB RESULT: PASS' in the Transcript."
