# OpenLane 1 style configuration (same content as config.json)
set ::env(DESIGN_NAME) nexa_failsafe_macro

set ::env(VERILOG_FILES) [list \
    $::env(DESIGN_DIR)/nexa_failsafe_macro.v \
    {*}[glob $::env(DESIGN_DIR)/../rtl/*.v] \
    $::env(DESIGN_DIR)/../../nexa_bus/nexa_apb/rtl/nexa_apb_regif.v \
    $::env(DESIGN_DIR)/../../nexa_common/rtl/nexa_cdc_sync.v ]

set ::env(CLOCK_PORT)   "clk"
set ::env(CLOCK_PERIOD) "20.0"

set ::env(DESIGN_IS_CORE) 0
set ::env(FP_SIZING)      "relative"
set ::env(FP_CORE_UTIL)   40
set ::env(PL_TARGET_DENSITY) 0.45
