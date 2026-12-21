// =============================================================================
//  NEXA-SoC | nexa_soc.f  -  complete RTL filelist of nexa_soc_min
//  Usage (run from the nexa/ root):  vlog -work work -f soc/nexa_soc.f
// =============================================================================
-f ip/nexa_bus/nexa_bus.f
-f ip/nexa_cpu/nexa_cpu.f
-f ip/nexa_dma/nexa_dma.f
-f ip/nexa_cam/nexa_cam.f
-f ip/nexa_npu/nexa_npu.f
-f ip/nexa_vision/nexa_vision.f
ip/nexa_debug/rtl/nexa_debug.v
ip/nexa_sdram/rtl/nexa_sdram.v

// Shared common RTL (nexa_cdc_sync from nexa_cam.f, nexa_sync_fifo from nexa_npu.f, nexa_apb_regif from nexa_bus.f)
ip/nexa_common/rtl/nexa_seq_div.v
ip/nexa_common/rtl/nexa_i2c_master.v
ip/nexa_common/rtl/nexa_spi_master.v

// Timer + PLIC + ISP
ip/nexa_timer/rtl/nexa_timer_ch.v
ip/nexa_timer/rtl/nexa_apb_timer.v
ip/nexa_plic/rtl/nexa_plic_gateway.v
ip/nexa_plic/rtl/nexa_plic_core.v
ip/nexa_plic/rtl/nexa_apb_plic.v
ip/nexa_isp/rtl/nexa_isp_unpack.v
ip/nexa_isp/rtl/nexa_isp_gray.v
ip/nexa_isp/rtl/nexa_isp_scale.v
ip/nexa_isp/rtl/nexa_isp_pack.v
ip/nexa_isp/rtl/nexa_isp_top.v

// Flight control loop: IMU -> Prefilter -> Fusion -> Position -> PID -> Mixer -> PWM/DShot
ip/nexa_imu/rtl/nexa_imu_txn.v
ip/nexa_imu/rtl/nexa_imu.v
ip/nexa_prefilter/rtl/nexa_prefilter.v
ip/nexa_fusion/rtl/nexa_fusion.v
ip/nexa_position/rtl/nexa_position.v
ip/nexa_pid/rtl/nexa_pid.v
ip/nexa_mixer/rtl/nexa_mixer.v
ip/nexa_pwm/rtl/nexa_dshot_tx.v
ip/nexa_pwm/rtl/nexa_pwm_gen.v
ip/nexa_pwm/rtl/nexa_pwm.v

// RC receiver + Failsafe
ip/nexa_rc/rtl/nexa_rc_tick.v
ip/nexa_rc/rtl/nexa_rc_sbus.v
ip/nexa_rc/rtl/nexa_rc_ppm.v
ip/nexa_rc/rtl/nexa_apb_rc.v
ip/nexa_failsafe/rtl/nexa_failsafe_wdt.v
ip/nexa_failsafe/rtl/nexa_failsafe_mon.v
ip/nexa_failsafe/rtl/nexa_failsafe_arm.v
ip/nexa_failsafe/rtl/nexa_apb_failsafe.v

// Peripherals: UART subsystem, CRC, ADC
ip/nexa_uart/core/rtl/nexa_uart_baud.v
ip/nexa_uart/core/rtl/nexa_uart_tx.v
ip/nexa_uart/core/rtl/nexa_uart_rx.v
ip/nexa_uart/core/rtl/nexa_apb_uart.v
ip/nexa_uart/uart0/rtl/nexa_uart0_top.v
ip/nexa_uart/uart1/rtl/nexa_uart1_top.v
ip/nexa_uart/gps/rtl/nexa_uart_gps_top.v
ip/nexa_uart/ss/rtl/nexa_uart_ss.v
ip/nexa_crc/rtl/nexa_crc_eng.v
ip/nexa_crc/rtl/nexa_crc_align.v
ip/nexa_crc/rtl/nexa_apb_crc.v
ip/nexa_i2c/rtl/nexa_i2c_core.v
ip/nexa_i2c/rtl/nexa_apb_i2c.v
ip/nexa_i2c/rtl/nexa_i2c_slot.v
ip/nexa_adc/rtl/nexa_adc_tick.v
ip/nexa_adc/rtl/nexa_adc_sar.v
ip/nexa_adc/rtl/nexa_adc_seq.v
ip/nexa_adc/rtl/nexa_adc_avg.v
ip/nexa_adc/rtl/nexa_adc_wdog.v
ip/nexa_adc/rtl/nexa_apb_adc.v
ip/nexa_pwrclk/rtl/nexa_icg.v
ip/nexa_pwrclk/rtl/nexa_clk_mux2.v
ip/nexa_pwrclk/rtl/nexa_pwr_seq.v
ip/nexa_pwrclk/rtl/nexa_apb_pwrclk.v
ip/nexa_pwrclk/rtl/nexa_pwrclk_slot.v
ip/nexa_flash/rtl/nexa_flash_core.v
ip/nexa_flash/rtl/nexa_apb_flash.v
ip/nexa_flash/rtl/nexa_flash_slot.v
ip/nexa_loopsync/rtl/nexa_loopsync_core.v
ip/nexa_loopsync/rtl/nexa_apb_loopsync.v
ip/nexa_loopsync/rtl/nexa_loopsync_slot.v
ip/nexa_gpio/rtl/nexa_gpio_bank.v
ip/nexa_gpio/rtl/nexa_boot_mode.v
ip/nexa_gpio/rtl/nexa_apb_gpio.v

soc/rtl/nexa_soc_min.v
