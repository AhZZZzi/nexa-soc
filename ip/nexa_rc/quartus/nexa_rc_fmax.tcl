# =============================================================================
#  NEXA-SoC | nexa_rc_fmax.tcl  -  block-level Quartus run of nexa_apb_rc
#  Gives Fmax / slack / resource numbers WITHOUT integrating the block in the SoC.
#
#  Usage (from ip/nexa_rc/quartus/, or use run_fmax.bat / run_fmax.sh):
#      quartus_sh -t nexa_rc_fmax.tcl                          ;# default parameters, 20 ns
#      quartus_sh -t nexa_rc_fmax.tcl HAS_SW=0 HAS_DIAG=0      ;# module parameters NAME=VALUE
#      quartus_sh -t nexa_rc_fmax.tcl PPM_EN=0 CH_W=11 MS_EXT=1 APB_LIGHT=1
#      quartus_sh -t nexa_rc_fmax.tcl RD16=1 TH_W=8 SYNC_REG=0 CH_W=11 PPM_SHIFT=1   ;# preset "compact"
#      quartus_sh -t nexa_rc_fmax.tcl PERIOD=6                 ;# push the clock to find the real Fmax
#
#  PERIOD=<ns> is not a module parameter: it sets the clock period of the run
#  (default 20 ns = the SoC's CLOCK_50). With a period the design cannot meet,
#  the worst setup slack turns negative and  Fmax ~= 1 / (PERIOD - slack).
#
#  Device and clock pin are the SoC's (Cyclone V 5CSXFC6D6F31C6, CLOCK_50 = PIN_AF14).
#  Results: output_files/nexa_rc_fmax.sta.rpt (Fmax summary), .sta.summary, .fit.summary.
#  FPGA numbers are for comparing design options against each other and against
#  the target period; they are not ASIC numbers. Registers: the fit summary gives
#  the flop count to compare with the hand count in the README.
# =============================================================================
package require ::quartus::project
package require ::quartus::flow

set rev nexa_rc_fmax
set top nexa_apb_rc

# ---- command line: NAME=VALUE (PERIOD is special, the rest are top parameters)
set period 20.0
set params {}
foreach a $quartus(args) {
    if {[regexp {^([A-Za-z_0-9]+)=(.+)$} $a -> n v]} {
        if {$n eq "PERIOD"} { set period $v } else { lappend params $n $v }
    }
}

# ---- SDC for this run: the shared template with the requested period
set fh [open ../constraints/nexa_rc_fpga.sdc r]
set sdc [read $fh]
close $fh
regsub {(-period )[0-9.]+} $sdc "\\1$period" sdc
set fh [open nexa_rc_run.sdc w]
puts -nonewline $fh $sdc
close $fh
puts "clock period = $period ns"

project_new $rev -overwrite -revision $rev

set_global_assignment -name FAMILY "Cyclone V"
set_global_assignment -name DEVICE 5CSXFC6D6F31C6
set_global_assignment -name TOP_LEVEL_ENTITY $top
set_global_assignment -name SEARCH_PATH ../../nexa_common/rtl
set_global_assignment -name NUM_PARALLEL_PROCESSORS 4
# a project created from Tcl writes its reports next to the .qpf by default;
# force the folder the launcher scripts (and .gitignore) expect
set_global_assignment -name PROJECT_OUTPUT_DIRECTORY output_files

foreach f {
    ../../nexa_common/rtl/nexa_cdc_sync.v
    ../../nexa_bus/nexa_apb/rtl/nexa_apb_regif.v
    ../rtl/nexa_rc_tick.v
    ../rtl/nexa_rc_sbus.v
    ../rtl/nexa_rc_ppm.v
    ../rtl/nexa_apb_rc.v
} {
    set_global_assignment -name VERILOG_FILE $f
}
set_global_assignment -name SDC_FILE nexa_rc_run.sdc

foreach {n v} $params {
    set_parameter -name $n $v
    puts "parameter $n = $v"
}

# clk on the board's dedicated clock input (CLOCK_50), as in the SoC project, so
# the fitter does not add non-dedicated clock routing delay
set_location_assignment PIN_AF14 -to clk

# every other port except rst_n becomes a virtual pin (block-level run: no pin
# planning, no I/O timing)
foreach p {
    psel penable pwrite paddr[*] pwdata[*] pstrb[*]
    prdata[*] pready pslverr
    rc_in_i tick_ms_i
    rc_valid_o rc_failsafe_o rc_frame_o rc_arm_o rc_thr_low_o rc_data_o[*]
} {
    set_instance_assignment -name VIRTUAL_PIN ON -to $p
}

project_close
project_open $rev -revision $rev
execute_flow -compile
project_close

# worst setup paths (slow 85C model): which path limits the speed. Wrapped in catch
# so that an API difference between Quartus versions can never break the run.
if {[catch {
    load_package sta
    project_open $rev -revision $rev
    create_timing_netlist
    read_sdc
    update_timing_netlist
    report_timing -setup -npaths 5 -detail full_path -file output_files/worst_paths.rpt
    delete_timing_netlist
    project_close
} err]} {
    puts "worst-path report skipped: $err"
}

# summary of the numbers that matter
foreach f [list output_files/$rev.sta.summary output_files/$rev.fit.summary] {
    if {[file exists $f]} {
        puts "\n===== $f ====="
        set fh [open $f r]; puts [read $fh]; close $fh
    }
}
puts "\nFmax details : output_files/$rev.sta.rpt   (search for \"Fmax Summary\")"
puts "Worst paths : output_files/worst_paths.rpt"
