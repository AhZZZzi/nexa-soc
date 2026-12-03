# ==========================================================
# NEXA-SoC | ADC INTEGRATION CHECK (slot wrapper + real APB mux)
# QuestaSim 2025.2 - run from ip/nexa_adc/sim. Touches no original file.
# ==========================================================
onerror {
    echo "========== SIMULATION ERROR =========="
}

if {[file exists work_soc]} { vdel -lib work_soc -all }
vlib work_soc

proc find_rec {dir name} {
    set hits {}
    foreach f [glob -nocomplain -directory $dir -types f $name] { lappend hits $f }
    foreach d [glob -nocomplain -directory $dir -types d *] {
        set t [file tail $d]
        if {[string match work* $t] || [string match *_bk $t]} { continue }
        foreach h [find_rec $d $name] { lappend hits $h }
    }
    return $hits
}
proc find_src {name} {
    set hits [lsort [find_rec ../.. $name]]
    set rtl  [lsearch -all -inline $hits */rtl/*]
    if {[llength $rtl] > 0} { set hits $rtl }
    if {[llength $hits] == 0} { error "$name not found anywhere under ../.. ([pwd])" }
    echo "  $name -> [lindex $hits 0]"
    return [lindex $hits 0]
}

# the mux includes nexa_addr_map.vh: point to the folder that holds it
set map_dir [file dirname [find_src nexa_addr_map.vh]]

echo "========== COMPILE RTL =========="
vlog -work work_soc +incdir+$map_dir [find_src nexa_apb_mux.v]
vlog -work work_soc [find_src nexa_apb_regif.v]
vlog -work work_soc [find_src nexa_cdc_sync.v]
vlog -work work_soc [find_src nexa_sync_fifo.v]
vlog -work work_soc ../rtl/nexa_adc_tick.v
vlog -work work_soc ../rtl/nexa_adc_sar.v
vlog -work work_soc ../rtl/nexa_adc_seq.v
vlog -work work_soc ../rtl/nexa_adc_avg.v
vlog -work work_soc ../rtl/nexa_adc_wdog.v
vlog -work work_soc ../rtl/nexa_apb_adc.v
vlog -work work_soc ../rtl/nexa_adc_slot.v

echo "========== COMPILE MODEL + TESTBENCH =========="
vlog -work work_soc ../model/nexa_adc_macro_model.v
vlog -work work_soc ../tb/tb_nexa_adc_soc.v

echo "========== RUN =========="
vsim -voptargs=+acc -lib work_soc work.tb_nexa_adc_soc
add wave -divider "BUS"
add wave sim:/tb_nexa_adc_soc/clk
add wave -radix hexadecimal sim:/tb_nexa_adc_soc/m_paddr
add wave sim:/tb_nexa_adc_soc/m_psel
add wave sim:/tb_nexa_adc_soc/m_penable
add wave -radix hexadecimal sim:/tb_nexa_adc_soc/mux_prdata
add wave sim:/tb_nexa_adc_soc/mux_pready
add wave sim:/tb_nexa_adc_soc/mux_pslverr
add wave -divider "ADC"
add wave sim:/tb_nexa_adc_soc/smp
add wave -radix hexadecimal sim:/tb_nexa_adc_soc/dac
add wave sim:/tb_nexa_adc_soc/irq
run -all
wave zoom full
echo "Look for 'TB RESULT: PASS' in the Transcript."
