# NEXA-SoC | DE10-Standard Quartus project generator
# Run:  quartus_sh -t create_project.tcl      (inside fpga/de10/quartus)
# Build firmware first (make -C ../../../soc/fw all).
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
    ../../../ip/nexa_bus/nexa_axi/rtl/nexa_axi_err_slave.v
    ../../../ip/nexa_bus/nexa_axi/rtl/nexa_axi_xbar.v
    ../../../ip/nexa_bus/nexa_axi/rtl/nexa_axi_skid.v
    ../../../ip/nexa_bus/nexa_axi/rtl/nexa_axil_reg_slice.v
    ../../../ip/nexa_bus/nexa_axi/rtl/nexa_axi_regif.v
    ../../../ip/nexa_bus/nexa_apb/rtl/nexa_apb_mux.v
    ../../../ip/nexa_bus/nexa_apb/rtl/nexa_apb_regif.v
    ../../../ip/nexa_bus/nexa_apb/rtl/nexa_apb_sysctrl.v
    ../../../ip/nexa_bus/nexa_bridge/rtl/nexa_axi2apb_bridge.v
    ../../../ip/nexa_bus/rtl/nexa_bus_top.v
    ../../../ip/nexa_common/rtl/nexa_cdc_sync.v
    ../../../ip/nexa_common/rtl/nexa_async_fifo.v
    ../../../ip/nexa_common/rtl/nexa_ram_sdp.v
    ../../../ip/nexa_common/rtl/nexa_sync_fifo.v
    ../../../ip/nexa_common/rtl/nexa_seq_mul.v
    ../../../ip/nexa_common/rtl/nexa_seq_div.v
    ../../../ip/nexa_common/rtl/nexa_i2c_master.v
    ../../../ip/nexa_common/rtl/nexa_spi_master.v
    ../../../ip/nexa_dma/rtl/nexa_dma.v
    ../../../ip/nexa_cam/rtl/nexa_dvp_rx.v
    ../../../ip/nexa_cam/rtl/nexa_dvp_gen.v
    ../../../ip/nexa_cam/rtl/nexa_cam_if.v
    ../../../ip/nexa_npu/rtl/nexa_npu_mac_pe.v
    ../../../ip/nexa_npu/rtl/nexa_npu_mac_array.v
    ../../../ip/nexa_npu/rtl/nexa_npu_post.v
    ../../../ip/nexa_npu/rtl/nexa_npu_pool.v
    ../../../ip/nexa_npu/rtl/nexa_npu_core.v
    ../../../ip/nexa_npu/rtl/nexa_npu_axi_m.v
    ../../../ip/nexa_npu/rtl/nexa_npu_ctrl.v
    ../../../ip/nexa_npu/rtl/nexa_npu_top.v
    ../../../ip/nexa_vision/rtl/nexa_vision_axi_m.v
    ../../../ip/nexa_vision/rtl/nexa_vision_flow.v
    ../../../ip/nexa_vision/rtl/nexa_vision_marker.v
    ../../../ip/nexa_vision/rtl/nexa_vision_top.v
    ../../../ip/nexa_debug/rtl/nexa_debug.v
    ../../../ip/nexa_sdram/rtl/nexa_sdram.v
    ../../../ip/nexa_timer/rtl/nexa_timer_ch.v
    ../../../ip/nexa_timer/rtl/nexa_apb_timer.v
    ../../../ip/nexa_plic/rtl/nexa_plic_gateway.v
    ../../../ip/nexa_plic/rtl/nexa_plic_core.v
    ../../../ip/nexa_plic/rtl/nexa_apb_plic.v
    ../../../ip/nexa_isp/rtl/nexa_isp_unpack.v
    ../../../ip/nexa_isp/rtl/nexa_isp_gray.v
    ../../../ip/nexa_isp/rtl/nexa_isp_scale.v
    ../../../ip/nexa_isp/rtl/nexa_isp_pack.v
    ../../../ip/nexa_isp/rtl/nexa_isp_top.v
    ../../../ip/nexa_imu/rtl/nexa_imu_txn.v
    ../../../ip/nexa_imu/rtl/nexa_imu.v
    ../../../ip/nexa_prefilter/rtl/nexa_prefilter.v
    ../../../ip/nexa_fusion/rtl/nexa_fusion.v
    ../../../ip/nexa_position/rtl/nexa_position.v
    ../../../ip/nexa_pid/rtl/nexa_pid.v
    ../../../ip/nexa_mixer/rtl/nexa_mixer.v
    ../../../ip/nexa_pwm/rtl/nexa_dshot_tx.v
    ../../../ip/nexa_pwm/rtl/nexa_pwm_gen.v
    ../../../ip/nexa_pwm/rtl/nexa_pwm.v
    ../../../ip/nexa_rc/rtl/nexa_rc_tick.v
    ../../../ip/nexa_rc/rtl/nexa_rc_sbus.v
    ../../../ip/nexa_rc/rtl/nexa_rc_ppm.v
    ../../../ip/nexa_rc/rtl/nexa_apb_rc.v
    ../../../ip/nexa_failsafe/rtl/nexa_failsafe_wdt.v
    ../../../ip/nexa_failsafe/rtl/nexa_failsafe_mon.v
    ../../../ip/nexa_failsafe/rtl/nexa_failsafe_arm.v
    ../../../ip/nexa_failsafe/rtl/nexa_apb_failsafe.v
    ../../../ip/nexa_uart/core/rtl/nexa_uart_baud.v
    ../../../ip/nexa_uart/core/rtl/nexa_uart_tx.v
    ../../../ip/nexa_uart/core/rtl/nexa_uart_rx.v
    ../../../ip/nexa_uart/core/rtl/nexa_apb_uart.v
    ../../../ip/nexa_uart/uart0/rtl/nexa_uart0_top.v
    ../../../ip/nexa_uart/uart1/rtl/nexa_uart1_top.v
    ../../../ip/nexa_uart/gps/rtl/nexa_uart_gps_top.v
    ../../../ip/nexa_uart/ss/rtl/nexa_uart_ss.v
    ../../../ip/nexa_crc/rtl/nexa_crc_eng.v
    ../../../ip/nexa_crc/rtl/nexa_crc_align.v
    ../../../ip/nexa_crc/rtl/nexa_apb_crc.v
    ../../../ip/nexa_i2c/rtl/nexa_i2c_core.v
    ../../../ip/nexa_i2c/rtl/nexa_apb_i2c.v
    ../../../ip/nexa_i2c/rtl/nexa_i2c_slot.v
    ../../../ip/nexa_adc/rtl/nexa_adc_tick.v
    ../../../ip/nexa_adc/rtl/nexa_adc_sar.v
    ../../../ip/nexa_adc/rtl/nexa_adc_seq.v
    ../../../ip/nexa_adc/rtl/nexa_adc_avg.v
    ../../../ip/nexa_adc/rtl/nexa_adc_wdog.v
    ../../../ip/nexa_adc/rtl/nexa_apb_adc.v
    ../../../ip/nexa_pwrclk/rtl/nexa_icg.v
    ../../../ip/nexa_pwrclk/rtl/nexa_clk_mux2.v
    ../../../ip/nexa_pwrclk/rtl/nexa_pwr_seq.v
    ../../../ip/nexa_pwrclk/rtl/nexa_apb_pwrclk.v
    ../../../ip/nexa_pwrclk/rtl/nexa_pwrclk_slot.v
    ../../../ip/nexa_flash/rtl/nexa_flash_core.v
    ../../../ip/nexa_flash/rtl/nexa_apb_flash.v
    ../../../ip/nexa_flash/rtl/nexa_flash_slot.v
    ../../../ip/nexa_loopsync/rtl/nexa_loopsync_core.v
    ../../../ip/nexa_loopsync/rtl/nexa_apb_loopsync.v
    ../../../ip/nexa_loopsync/rtl/nexa_loopsync_slot.v
    ../../../ip/nexa_gpio/rtl/nexa_gpio_bank.v
    ../../../ip/nexa_gpio/rtl/nexa_boot_mode.v
    ../../../ip/nexa_gpio/rtl/nexa_apb_gpio.v
} {
    set_global_assignment -name VERILOG_FILE $f
}
set_instance_assignment -name SYNCHRONIZER_IDENTIFICATION "FORCED IF ASYNCHRONOUS" -to "*|nexa_cdc_sync:*|sh_q[*]"
project_close
