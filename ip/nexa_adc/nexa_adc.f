// =============================================================================
//  NEXA-SoC | nexa_adc.f  -  RTL filelist for the SAR ADC controller (synthesisable)
//  Usage (run from the nexa/ root):  vlog -work work -f ip/nexa_adc/nexa_adc.f
//  Single-IP checks:  scripts/lint.sh        nexa_apb_adc ip/nexa_adc/nexa_adc.f
//                     scripts/synth_check.sh nexa_apb_adc ip/nexa_adc/nexa_adc.f
//  Note: nexa_cdc_sync.v (nexa_common), nexa_sync_fifo.v (nexa_common) and
//  nexa_apb_regif.v (nexa_bus/apb) are shared with other filelists: do not list
//  them twice when combined.
//  The analog macro behavioural model (ip/nexa_adc/model/) is simulation only
//  and is NOT part of this list.
// =============================================================================
+incdir+ip/nexa_common/rtl

ip/nexa_common/rtl/nexa_cdc_sync.v
ip/nexa_common/rtl/nexa_sync_fifo.v
ip/nexa_bus/nexa_apb/rtl/nexa_apb_regif.v

ip/nexa_adc/rtl/nexa_adc_tick.v
ip/nexa_adc/rtl/nexa_adc_sar.v
ip/nexa_adc/rtl/nexa_adc_seq.v
ip/nexa_adc/rtl/nexa_adc_avg.v
ip/nexa_adc/rtl/nexa_adc_wdog.v
ip/nexa_adc/rtl/nexa_apb_adc.v
ip/nexa_adc/rtl/nexa_adc_slot.v        // plug-in wrapper (APB slot vectors)
