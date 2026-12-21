// =============================================================================
//  NEXA-SoC | nexa_i2c.f  -  RTL filelist for the APB I2C controller
//  Usage (run from the nexa/ root):  vlog -work work -f ip/nexa_i2c/nexa_i2c.f
//  Single-IP checks:  scripts/lint.sh        nexa_apb_i2c ip/nexa_i2c/nexa_i2c.f
//                     scripts/synth_check.sh nexa_apb_i2c ip/nexa_i2c/nexa_i2c.f
//  Note: nexa_sync_fifo.v, nexa_i2c_master.v (nexa_common) and nexa_apb_regif.v
//  (nexa_bus/nexa_apb) are shared with other filelists: do not list them twice
//  when combined in soc/nexa_soc.f.
// =============================================================================
+incdir+ip/nexa_common/rtl

ip/nexa_common/rtl/nexa_sync_fifo.v
ip/nexa_common/rtl/nexa_i2c_master.v
ip/nexa_bus/nexa_apb/rtl/nexa_apb_regif.v

ip/nexa_i2c/rtl/nexa_i2c_core.v
ip/nexa_i2c/rtl/nexa_apb_i2c.v
ip/nexa_i2c/rtl/nexa_i2c_slot.v         // plug-in wrapper (APB slot vectors)
