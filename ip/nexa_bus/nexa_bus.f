// =============================================================================
//  NEXA-SoC | nexa_bus.f  -  RTL filelist for the bus subsystem
//  Usage (run from the nexa/ root):  vlog -work work -f ip/nexa_bus/nexa_bus.f
// =============================================================================
+incdir+ip/nexa_common/rtl

// ---- memory (SRAM / Boot ROM) ----
-f ip/nexa_sram/nexa_sram.f
-f ip/nexa_boot_rom/nexa_boot_rom.f

// ---- AXI ----
ip/nexa_bus/nexa_axi/rtl/nexa_axi_skid.v
ip/nexa_bus/nexa_axi/rtl/nexa_axil_reg_slice.v
ip/nexa_bus/nexa_axi/rtl/nexa_axi_err_slave.v
ip/nexa_bus/nexa_axi/rtl/nexa_axi_xbar.v
ip/nexa_bus/nexa_axi/rtl/nexa_axi_regif.v

// ---- APB ----
ip/nexa_bus/nexa_apb/rtl/nexa_apb_mux.v
ip/nexa_bus/nexa_apb/rtl/nexa_apb_regif.v
ip/nexa_bus/nexa_apb/rtl/nexa_apb_sysctrl.v

// ---- bridge ----
ip/nexa_bus/nexa_bridge/rtl/nexa_axi2apb_bridge.v

// ---- top ----
ip/nexa_bus/rtl/nexa_bus_top.v