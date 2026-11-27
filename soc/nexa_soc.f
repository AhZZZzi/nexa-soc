// =============================================================================
//  NEXA-SoC | nexa_soc.f  -  complete RTL filelist of nexa_soc_min
//  Usage (run from the nexa/ root):  vlog -work work -f soc/nexa_soc.f
// =============================================================================
-f ip/nexa_bus/nexa_bus.f
-f ip/nexa_cpu/nexa_cpu.f
-f ip/nexa_dma/nexa_dma.f
-f ip/nexa_cam/nexa_cam.f
-f ip/nexa_npu/nexa_npu.f

soc/rtl/nexa_soc_min.v