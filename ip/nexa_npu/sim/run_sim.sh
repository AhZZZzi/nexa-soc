#!/bin/sh
# NEXA NPU regression (Icarus Verilog). Run from the nexa/ root:
#   sh ip/nexa_npu/sim/run_sim.sh            # all tests
#   sh ip/nexa_npu/sim/run_sim.sh top        # one of: pe array post top soc
set -e
IP=ip
OUT=${TMPDIR:-/tmp}/nexa_npu_sim
mkdir -p "$OUT"
NPU="$IP/nexa_npu/rtl/nexa_npu_mac_pe.v $IP/nexa_npu/rtl/nexa_npu_mac_array.v $IP/nexa_npu/rtl/nexa_npu_post.v \
     $IP/nexa_npu/rtl/nexa_npu_fifo.v $IP/nexa_npu/rtl/nexa_npu_wmem.v $IP/nexa_npu/rtl/nexa_npu_window.v \
     $IP/nexa_npu/rtl/nexa_npu_dma_if.v $IP/nexa_npu/rtl/nexa_npu_ctrl.v $IP/nexa_npu/rtl/nexa_npu_top.v"
REGIF=$IP/nexa_bus/nexa_axi/rtl/nexa_axi_regif.v
BUS="$IP/nexa_sram/rtl/nexa_mem_1rw.v $IP/nexa_sram/rtl/nexa_axi_sram.v $IP/nexa_boot_rom/rtl/nexa_boot_rom.v \
     $IP/nexa_bus/nexa_axi/rtl/nexa_axi_skid.v $IP/nexa_bus/nexa_axi/rtl/nexa_axil_reg_slice.v \
     $IP/nexa_bus/nexa_axi/rtl/nexa_axi_err_slave.v $IP/nexa_bus/nexa_axi/rtl/nexa_axi_xbar.v \
     $IP/nexa_bus/nexa_apb/rtl/nexa_apb_mux.v $IP/nexa_common/rtl/nexa_apb_regif.v \
     $IP/nexa_bus/nexa_apb/rtl/nexa_apb_sysctrl.v $IP/nexa_bus/nexa_bridge/rtl/nexa_axi2apb_bridge.v \
     $IP/nexa_bus/rtl/nexa_bus_top.v"
TB=$IP/nexa_npu/tb
run() {   # name sources...
    name=$1; shift
    iverilog -g2005 -I $IP/nexa_common/rtl -o "$OUT/$name.vvp" "$@"
    vvp "$OUT/$name.vvp" | grep -E "FAIL|RESULT|CYCLES|checks" || true
}
want=${1:-all}
[ $want = all -o $want = pe    ] && run pe    $IP/nexa_npu/rtl/nexa_npu_mac_pe.v $TB/tb_nexa_npu_mac_pe.v
[ $want = all -o $want = array ] && run array $IP/nexa_npu/rtl/nexa_npu_mac_pe.v $IP/nexa_npu/rtl/nexa_npu_mac_array.v $TB/tb_nexa_npu_mac_array.v
[ $want = all -o $want = post  ] && run post  $IP/nexa_npu/rtl/nexa_npu_post.v $TB/tb_nexa_npu_post.v
[ $want = all -o $want = top   ] && run top   $NPU $REGIF $TB/tb_nexa_npu_top.v
[ $want = all -o $want = soc   ] && run soc   $BUS $REGIF $NPU $TB/tb_nexa_npu_soc.v
exit 0