// =============================================================================
//  NEXA-SoC | nexa_npu.f  -  RTL filelist for the NPU
//  Usage (run from the nexa/ root):  vlog -work work -f ip/nexa_npu/nexa_npu.f
//  Note: nexa_axi_regif.v comes from nexa_bus.f (do not list it twice).
// =============================================================================
+incdir+ip/nexa_common/rtl
ip/nexa_common/rtl/nexa_ram_sdp.v
ip/nexa_common/rtl/nexa_sync_fifo.v
ip/nexa_common/rtl/nexa_seq_mul.v
ip/nexa_npu/rtl/nexa_npu_mac_pe.v
ip/nexa_npu/rtl/nexa_npu_mac_array.v
ip/nexa_npu/rtl/nexa_npu_post.v
ip/nexa_npu/rtl/nexa_npu_pool.v
ip/nexa_npu/rtl/nexa_npu_core.v
ip/nexa_npu/rtl/nexa_npu_axi_m.v
ip/nexa_npu/rtl/nexa_npu_ctrl.v
ip/nexa_npu/rtl/nexa_npu_top.v