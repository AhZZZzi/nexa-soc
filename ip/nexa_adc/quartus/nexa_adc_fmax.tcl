# =============================================================================
#  NEXA-SoC | nexa_adc_fmax.tcl  -  block-level Quartus run of nexa_apb_adc
#  Gives Fmax / slack / resource numbers WITHOUT integrating the block in the SoC.
#
#  Usage (from ip/nexa_adc/quartus/, or use run_fmax.bat / run_fmax.sh):
#      quartus_sh -t nexa_adc_fmax.tcl                      ;# default parameters, 20 ns
#      quartus_sh -t nexa_adc_fmax.tcl RES_PIPE=1           ;# module parameters NAME=VALUE
#      quartus_sh -t nexa_adc_fmax.tcl NUM_CH=8 RES=16 OVS_MAX=3 RES_PIPE=1
#      quartus_sh -t nexa_adc_fmax.tcl PERIOD=6             ;# push the clock to find the real Fmax
#
#  PERIOD=<ns> is not a module parameter: it sets the clock period of the run
#  (default 20 ns = the SoC's CLOCK_50). With a period the design cannot meet,
#  the worst setup slack turns negative and  Fmax ~= 1 / (PERIOD - slack).
#
#  Device and clock pin are the SoC's (Cyclone V 5CSXFC6D6F31C6, CLOCK_50 = PIN_AF14).
#  Results: output_files/nexa_adc_fmax.sta.rpt (Fmax summary), .sta.summary, .fit.summary.
#  FPGA numbers are for comparing design options against each other and against
#  the target period; they are not ASIC numbers.
# =============================================================================
package require ::quartus::project
package require ::quartus::flow

set rev nexa_adc_fmax
set top nexa_apb_adc

# ---- command line: NAME=VALUE (PERIOD is special, the rest are top parameters)
set period 20.0
set params {}
foreach a $quartus(args) {
    if {[regexp {^([A-Za-z_0-9]+)=(.+)$} $a -> n v]} {
        if {$n eq "PERIOD"} { set period $v } else { lappend params $n $v }
    }
}

# ---- SDC for this run: the shared template with the requested period
set fh [open ../constraints/nexa_adc_fpga.sdc r]
set sdc [read $fh]
close $fh
regsub {(-period )[0-9.]+} $sdc "\\1$period" sdc
set fh [open nexa_adc_run.sdc w]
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
    ../../nexa_common/rtl/nexa_sync_fifo.v
    ../../nexa_bus/nexa_apb/rtl/nexa_apb_regif.v
    ../rtl/nexa_adc_tick.v
    ../rtl/nexa_adc_sar.v
    ../rtl/nexa_adc_seq.v
    ../rtl/nexa_adc_avg.v
    ../rtl/nexa_adc_wdog.v
    ../rtl/nexa_apb_adc.v
} {
    set_global_assignment -name VERILOG_FILE $f
}
set_global_assignment -name SDC_FILE nexa_adc_run.sdc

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
    adc_pd_o adc_smp_o adc_ch_o[*] adc_dac_o[*] adc_cmp_i
    ext_trig_i[*] stream_vld_o stream_ch_o[*] stream_data_o[*] irq_o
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
