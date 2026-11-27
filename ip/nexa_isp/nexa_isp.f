// =============================================================================
//  NEXA-SoC | nexa_isp.f  -  RTL filelist for the ISP
//  Usage (run from the nexa/ root):  vlog -work work -f ip/nexa_isp/nexa_isp.f
//  Note: nexa_apb_regif.v comes from nexa_bus.f (do not list it twice).
// =============================================================================
+incdir+ip/nexa_common/rtl
ip/nexa_common/rtl/nexa_ram_sdp.v
ip/nexa_common/rtl/nexa_sync_fifo.v
ip/nexa_common/rtl/nexa_seq_mul.v
ip/nexa_common/rtl/nexa_seq_div.v
ip/nexa_isp/rtl/nexa_isp_unpack.v
ip/nexa_isp/rtl/nexa_isp_gray.v
ip/nexa_isp/rtl/nexa_isp_scale.v
ip/nexa_isp/rtl/nexa_isp_pack.v
ip/nexa_isp/rtl/nexa_isp_top.v