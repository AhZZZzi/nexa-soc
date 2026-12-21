// =============================================================================
//  NEXA-SoC | nexa_crc.f  -  RTL filelist for the programmable CRC peripheral
//  Usage (run from the nexa/ root):  vlog -work work -f ip/nexa_crc/nexa_crc.f
//  Single-IP checks:  scripts/lint.sh        nexa_apb_crc ip/nexa_crc/nexa_crc.f
//                     scripts/synth_check.sh nexa_apb_crc ip/nexa_crc/nexa_crc.f
//  Note: nexa_sync_fifo.v (nexa_common) and nexa_apb_regif.v (nexa_bus/apb) are
//  shared with other filelists: do not list them twice when combined.
// =============================================================================
+incdir+ip/nexa_common/rtl

ip/nexa_common/rtl/nexa_sync_fifo.v
ip/nexa_bus/nexa_apb/rtl/nexa_apb_regif.v

ip/nexa_crc/rtl/nexa_crc_eng.v
ip/nexa_crc/rtl/nexa_crc_align.v
ip/nexa_crc/rtl/nexa_apb_crc.v
ip/nexa_crc/rtl/nexa_crc_slot.v        // plug-in wrapper (APB slot vectors)
