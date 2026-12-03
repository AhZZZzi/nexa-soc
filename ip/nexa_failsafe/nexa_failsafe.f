// =============================================================================
//  NEXA-SoC | nexa_failsafe.f  -  RTL filelist for the failsafe / watchdog / arm IP
//  Usage (run from the nexa/ root):  vlog -work work -f ip/nexa_failsafe/nexa_failsafe.f
//  Note: nexa_cdc_sync.v (nexa_common) and nexa_apb_regif.v (nexa_bus/apb) are
//  shared with nexa_plic.f / nexa_bus.f: do not list them twice when combined.
// =============================================================================
+incdir+ip/nexa_common/rtl
ip/nexa_common/rtl/nexa_cdc_sync.v
ip/nexa_bus/nexa_apb/rtl/nexa_apb_regif.v
ip/nexa_failsafe/rtl/nexa_failsafe_wdt.v
ip/nexa_failsafe/rtl/nexa_failsafe_mon.v
ip/nexa_failsafe/rtl/nexa_failsafe_arm.v
ip/nexa_failsafe/rtl/nexa_apb_failsafe.v
