// =============================================================================
//  NEXA-SoC | nexa_soc.f  -  complete RTL filelist of nexa_soc_min
//  Usage (run from the nexa/ root):  vlog -work work -f soc/nexa_soc.f
// =============================================================================
-f ip/nexa_bus/nexa_bus.f
-f ip/nexa_cpu/nexa_cpu.f
-f ip/nexa_dma/nexa_dma.f
-f ip/nexa_cam/nexa_cam.f
-f ip/nexa_npu/nexa_npu.f

ip/nexa_common/rtl/nexa_seq_div.v
ip/nexa_timer/rtl/nexa_timer_ch.v
ip/nexa_timer/rtl/nexa_apb_timer.v
ip/nexa_plic/rtl/nexa_plic_gateway.v
ip/nexa_plic/rtl/nexa_plic_core.v
ip/nexa_plic/rtl/nexa_apb_plic.v
ip/nexa_isp/rtl/nexa_isp_unpack.v
ip/nexa_isp/rtl/nexa_isp_gray.v
ip/nexa_isp/rtl/nexa_isp_scale.v
ip/nexa_isp/rtl/nexa_isp_pack.v
ip/nexa_isp/rtl/nexa_isp_top.v

soc/rtl/nexa_soc_min.v