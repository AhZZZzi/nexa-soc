// =============================================================================
//  NEXA-SoC | nexa_gpio.f  -  RTL filelist for GPIO + boot-mode pins
//  Usage (run from the nexa/ root):  vlog -work work -f ip/nexa_gpio/nexa_gpio.f
//  Note: nexa_cdc_sync.v (nexa_common) and nexa_apb_regif.v (nexa_bus/apb) are
//  shared with nexa_cam.f / nexa_bus.f: do not list them twice when combined.
// =============================================================================
+incdir+ip/nexa_common/rtl
ip/nexa_common/rtl/nexa_cdc_sync.v
ip/nexa_bus/nexa_apb/rtl/nexa_apb_regif.v
ip/nexa_gpio/rtl/nexa_gpio_bank.v
ip/nexa_gpio/rtl/nexa_boot_mode.v
ip/nexa_gpio/rtl/nexa_apb_gpio.v