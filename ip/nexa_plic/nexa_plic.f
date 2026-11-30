// =============================================================================
//  NEXA-SoC | nexa_plic.f  -  RTL filelist for the PLIC
//  Usage (run from the nexa/ root):  vlog -work work -f ip/nexa_plic/nexa_plic.f
//  Note: nexa_cdc_sync.v (nexa_common) and nexa_apb_regif.v (nexa_bus/apb) are
//  shared with nexa_cam.f / nexa_bus.f: do not list them twice when combined.
// =============================================================================
+incdir+ip/nexa_common/rtl
ip/nexa_common/rtl/nexa_cdc_sync.v
ip/nexa_bus/nexa_apb/rtl/nexa_apb_regif.v
ip/nexa_plic/rtl/nexa_plic_gateway.v
ip/nexa_plic/rtl/nexa_plic_core.v
ip/nexa_plic/rtl/nexa_apb_plic.v
