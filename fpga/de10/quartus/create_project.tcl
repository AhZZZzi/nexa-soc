# NEXA-SoC | DE10-Standard Quartus project generator
# Run:  quartus_sh -t create_project.tcl      (inside fpga/de10/quartus)
# Copy soc/fw/boot.hex next to the generated .qpf before compiling.
project_new nexa_de10 -overwrite
set_global_assignment -name FAMILY "Cyclone V"
set_global_assignment -name DEVICE 5CSXFC6D6F31C6
set_global_assignment -name TOP_LEVEL_ENTITY de10_top
set_global_assignment -name SEARCH_PATH ../../../ip/nexa_common/rtl
set_global_assignment -name SDC_FILE ../de10_top.sdc

foreach f {
    ../rtl/de10_top.v
    ../rtl/nexa_hex7seg.v
    ../rtl/nexa_apb_dbgio.v
    ../../../soc/rtl/nexa_soc_min.v
    ../../../ip/nexa_cpu/third_party/picorv32/picorv32.v
    ../../../ip/nexa_cpu/rtl/nexa_cpu_top.v
    ../../../ip/nexa_sram/rtl/nexa_mem_1rw.v
    ../../../ip/nexa_sram/rtl/nexa_axi_sram.v
    ../../../ip/nexa_boot_rom/rtl/nexa_boot_rom.v
    ../../../ip/nexa_bus/axi/rtl/nexa_axi_err_slave.v
    ../../../ip/nexa_bus/axi/rtl/nexa_axi_xbar.v
    ../../../ip/nexa_bus/nexa_apb/rtl/nexa_apb_mux.v
    ../../../ip/nexa_bus/nexa_apb/rtl/nexa_apb_regif.v
    ../../../ip/nexa_bus/nexa_apb/rtl/nexa_apb_sysctrl.v
    ../../../ip/nexa_bus/bridge/rtl/nexa_axi2apb_bridge.v
    ../../../ip/nexa_bus/rtl/nexa_bus_top.v
} {
    set_global_assignment -name VERILOG_FILE $f
}
project_close
