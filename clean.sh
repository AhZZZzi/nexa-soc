#!/bin/bash
# NEXA-SoC | clean.sh | remove generated files (simulation, Quartus, caches)
# Usage (run from anywhere):
#   ./clean.sh        list what would be removed (nothing is deleted)
#   ./clean.sh -y     delete it
# Never touches rtl/, tb/, fw sources, sim scripts (*.sh, *.do, *.py), .f files,
# soc/fw/build/*.hex, fpga/de10/quartus/{*.qsf,*.qpf,*.tcl}.
cd "$(dirname "$0")" || exit 1
DO=0; [ "$1" = "-y" ] && DO=1

PATHS=()
add() { while IFS= read -r p; do [ -n "$p" ] && PATHS+=("${p#./}"); done < <("$@" 2>/dev/null); }

# Quartus: databases, reports, programming files, generated netlists, user state
for d in db incremental_db output_files simulation qdb .qsys_edit; do
    [ -d fpga/de10/quartus/$d ] && PATHS+=("fpga/de10/quartus/$d")
done
add find fpga/de10/quartus -maxdepth 1 -type f \( -name "*.qws" -o -name "*.rpt" -o -name "*.summary" \
        -o -name "c5_pin_model_dump.txt" -o -name "serv_req_info.txt" -o -name "*.jdi" -o -name "*.sld" \)

# simulators (Questa/ModelSim, Icarus, Verilator) inside every sim/ folder
add find ip soc -type d \( -path "*/sim/work" -o -path "*/sim/build" -o -path "*/sim/obj_dir" \
        -o -path "*/sim/sim_build" -o -path "*/sim/regress_work" \)
add find ip soc -type f -path "*/sim/*" \( -name "transcript" -o -name "*.wlf" -o -name "*.vcd" \
        -o -name "*.fst" -o -name "*.vvp" -o -name "modelsim.ini" -o -name "*.log" \)

# python / editor caches anywhere
add find . -type d \( -name "__pycache__" -o -name ".pytest_cache" \)
add find . -type f \( -name "*.pyc" -o -name "*~" -o -name "*.bak" -o -name ".DS_Store" -o -name "Thumbs.db" \)

# firmware intermediates (the .hex files are kept on purpose)
add find soc/fw/build ip/nexa_cpu/fw -type f \( -name "*.elf" -o -name "*.bin" -o -name "*.o" -o -name "*.map" \)

[ ${#PATHS[@]} -eq 0 ] && { echo "nothing to clean"; exit 0; }

# keep only top-most paths (skip entries that live inside another listed path)
printf '%s\n' "${PATHS[@]}" | sort -u | awk '
    { n = split($0, a, "/"); pre = ""; skip = 0
      for (i = 1; i < n; i++) { pre = (i == 1) ? a[1] : pre "/" a[i]; if (pre in seen) { skip = 1; break } }
      if (!skip) { seen[$0] = 1; print } }' |
while IFS= read -r p; do
    sz=$(du -sk "$p" 2>/dev/null | cut -f1)
    if [ $DO -eq 1 ]; then rm -rf -- "$p"; echo "removed  ${sz} KB  $p"
    else echo "would remove  ${sz} KB  $p"; fi
done
[ $DO -eq 1 ] || echo "(dry run - use ./clean.sh -y to delete)"