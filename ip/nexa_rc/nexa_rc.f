// =============================================================================
//  NEXA-SoC | nexa_rc.f  -  RTL filelist for the RC input (SBUS / PPM) IP
//  Usage (run from the nexa/ root):  vlog -work work -f ip/nexa_rc/nexa_rc.f
//  Note: nexa_cdc_sync.v (nexa_common) and nexa_apb_regif.v (nexa_bus/apb) are
//  shared with other filelists: do not list them twice when combined.
// =============================================================================
+incdir+ip/nexa_common/rtl
ip/nexa_common/rtl/nexa_cdc_sync.v
ip/nexa_bus/nexa_apb/rtl/nexa_apb_regif.v

ip/nexa_rc/rtl/nexa_rc_tick.v
ip/nexa_rc/rtl/nexa_rc_sbus.v
ip/nexa_rc/rtl/nexa_rc_ppm.v
ip/nexa_rc/rtl/nexa_apb_rc.v
// Plug-in wrapper (APB slot vectors)
ip/nexa_rc/rtl/nexa_rc_slot.v
