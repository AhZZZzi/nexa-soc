# NEXA-SoC | Boot ROM (AXI4 wrapper) simulation - QuestaSim
# Run from ip/nexa_boot_rom/sim:   vsim -c -do run_sim_axi.do
if {[file exists work]} { vdel -lib work -all }
vlib work
vlog -work work ../../nexa_sram/rtl/nexa_mem_1rw.v
vlog -work work ../../nexa_sram/rtl/nexa_axi_sram.v
vlog -work work ../rtl/nexa_boot_rom.v
vlog -work work ../tb/tb_nexa_boot_rom_axi.v
vsim -voptargs=+acc -onfinish stop work.tb_nexa_boot_rom_axi
run -all
echo "Look for 'TB RESULT: PASS' in the Transcript."