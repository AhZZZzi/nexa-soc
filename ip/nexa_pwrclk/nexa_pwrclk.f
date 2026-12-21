// =============================================================================
//  NEXA-SoC | nexa_pwrclk.f  -  RTL filelist for Power/Clock/Reset controller
//  Usage (run from the nexa/ root):  vlog -work work -f ip/nexa_pwrclk/nexa_pwrclk.f
//  Single-IP checks:  scripts/lint.sh        nexa_apb_pwrclk ip/nexa_pwrclk/nexa_pwrclk.f
//                     scripts/synth_check.sh nexa_apb_pwrclk ip/nexa_pwrclk/nexa_pwrclk.f
//  Note: nexa_cdc_sync.v (nexa_common) and nexa_apb_regif.v (nexa_bus/apb) are
//  shared with other filelists: do not list them twice when combined.
// =============================================================================
+incdir+ip/nexa_common/rtl

ip/nexa_common/rtl/nexa_cdc_sync.v
ip/nexa_bus/nexa_apb/rtl/nexa_apb_regif.v

ip/nexa_pwrclk/rtl/nexa_icg.v
ip/nexa_pwrclk/rtl/nexa_clk_mux2.v
ip/nexa_pwrclk/rtl/nexa_pwr_seq.v
ip/nexa_pwrclk/rtl/nexa_apb_pwrclk.v
ip/nexa_pwrclk/rtl/nexa_pwrclk_slot.v     // plug-in wrapper (APB slot vectors)
