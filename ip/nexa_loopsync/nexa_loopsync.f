// =============================================================================
//  NEXA-SoC | nexa_loopsync.f  -  RTL filelist for Loop Sync / DRDY Trigger IP
//  Usage (run from the nexa/ root):  vlog -work work -f ip/nexa_loopsync/nexa_loopsync.f
//  Single-IP checks:  scripts/lint.sh        nexa_apb_loopsync ip/nexa_loopsync/nexa_loopsync.f
//                     scripts/synth_check.sh nexa_apb_loopsync ip/nexa_loopsync/nexa_loopsync.f
// =============================================================================
+incdir+ip/nexa_common/rtl

ip/nexa_bus/nexa_apb/rtl/nexa_apb_regif.v
ip/nexa_loopsync/rtl/nexa_loopsync_core.v
ip/nexa_loopsync/rtl/nexa_apb_loopsync.v
ip/nexa_loopsync/rtl/nexa_loopsync_slot.v
