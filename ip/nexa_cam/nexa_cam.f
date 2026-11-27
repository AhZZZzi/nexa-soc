// =============================================================================
//  NEXA-SoC | nexa_cam.f  -  RTL filelist for the camera interface
//  Usage (run from the nexa/ root):  vlog -work work -f ip/nexa_cam/nexa_cam.f
//  Note: nexa_axi_regif.v comes from nexa_bus.f (do not list it twice when both
//  lists are used together).
// =============================================================================
+incdir+ip/nexa_common/rtl
ip/nexa_common/rtl/nexa_cdc_sync.v
ip/nexa_common/rtl/nexa_async_fifo.v
ip/nexa_cam/rtl/nexa_dvp_rx.v
ip/nexa_cam/rtl/nexa_cam_if.v