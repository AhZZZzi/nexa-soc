// =============================================================================
//  NEXA-SoC | nexa_flash.f  -  RTL filelist for the APB SPI Flash controller
//  Usage (run from the nexa/ root):  vlog -work work -f ip/nexa_flash/nexa_flash.f
//  Single-IP checks:  scripts/lint.sh        nexa_apb_flash ip/nexa_flash/nexa_flash.f
//                     scripts/synth_check.sh nexa_apb_flash ip/nexa_flash/nexa_flash.f
//  Note: nexa_sync_fifo.v, nexa_spi_master.v (nexa_common) and nexa_apb_regif.v
//  (nexa_bus/nexa_apb) are shared with other filelists: do not list them twice
//  when combined in soc/nexa_soc.f.
// =============================================================================
+incdir+ip/nexa_common/rtl

ip/nexa_common/rtl/nexa_sync_fifo.v
ip/nexa_common/rtl/nexa_spi_master.v
ip/nexa_bus/nexa_apb/rtl/nexa_apb_regif.v

ip/nexa_flash/rtl/nexa_flash_core.v
ip/nexa_flash/rtl/nexa_apb_flash.v
ip/nexa_flash/rtl/nexa_flash_slot.v
