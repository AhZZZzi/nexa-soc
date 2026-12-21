// =============================================================================
//  NEXA-SoC | nexa_rc_tb_ext.f  -  filelist of the EXTENDED testbench
//  Usage (run from the nexa/ root):
//    vlog -work work -f ip/nexa_rc/nexa_rc_tb_ext.f
//    vsim -c work.tb_nexa_rc_ext -do "run -all; quit"
//  Look for "TB RESULT: PASS" in the transcript.
// =============================================================================
-f ip/nexa_rc/nexa_rc.f
ip/nexa_rc/tb/tb_nexa_rc_ext.v
