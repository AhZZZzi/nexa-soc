// =============================================================================
//  NEXA-SoC | nexa_rc_tb.f  -  filelist of the testbench
//  Usage (run from the nexa/ root):
//    vlog -work work -f ip/nexa_rc/nexa_rc_tb.f
//    vsim -c work.tb_nexa_rc -do "run -all; quit"
//  Look for "TB RESULT: PASS" in the transcript.
// =============================================================================
-f ip/nexa_rc/nexa_rc.f
ip/nexa_rc/tb/tb_nexa_rc.v
