// =============================================================================
//  NEXA-SoC | nexa_failsafe_tb.f  -  filelists of the two testbenches
//  Usage (run from the nexa/ root):
//    unit TB :  vlog -work work -f ip/nexa_failsafe/nexa_failsafe_tb.f
//               vsim -c work.tb_nexa_failsafe     -do "run -all; quit"
//    bus  TB :  vsim -c work.tb_nexa_failsafe_bus -do "run -all; quit"
// =============================================================================
-f ip/nexa_failsafe/nexa_failsafe.f
ip/nexa_timer/rtl/nexa_timer_ch.v
ip/nexa_timer/rtl/nexa_apb_timer.v
ip/nexa_bus/nexa_apb/rtl/nexa_apb_mux.v
ip/nexa_failsafe/tb/tb_nexa_failsafe.v
ip/nexa_failsafe/tb/tb_nexa_failsafe_bus.v
