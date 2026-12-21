#!/usr/bin/env bash
# NEXA-SoC | run RC input simulation (QuestaSim or Icarus Verilog)
#   ./run_sim.sh                  Questa GUI (run_sim.do)
#   ./run_sim.sh --batch          Questa console (also accepts: batch)
#   ./run_sim.sh --iverilog       Icarus Verilog console (also accepts: iverilog)
#   ./run_sim.sh --ext            Extended testbench in Questa console (also: ext)
#   ./run_sim.sh --ext-iverilog   Extended testbench in Icarus (also: ext-iverilog)
cd "$(dirname "$0")" || exit 1

MODE="${1:-}"
ROOT="$(cd ../../.. && pwd)"

find_vsim() {
    if command -v vsim >/dev/null 2>&1; then
        echo "vsim"
    elif command -v vsim.exe >/dev/null 2>&1; then
        echo "vsim.exe"
    elif [ -x "/c/altera_lite/25.1std/questa_fse/win64/vsim.exe" ]; then
        echo "/c/altera_lite/25.1std/questa_fse/win64/vsim.exe"
    elif [ -x "/mnt/c/altera_lite/25.1std/questa_fse/win64/vsim.exe" ]; then
        echo "/mnt/c/altera_lite/25.1std/questa_fse/win64/vsim.exe"
    fi
}

case "$MODE" in
  --iverilog|iverilog)
    cd "$ROOT" || exit 1
    mkdir -p ip/nexa_rc/sim/build
    iverilog -g2005 -Wall \
      -o ip/nexa_rc/sim/build/tb_nexa_rc.vvp \
      -f ip/nexa_rc/nexa_rc.f \
      ip/nexa_rc/tb/tb_nexa_rc.v || exit 1
    vvp -n ip/nexa_rc/sim/build/tb_nexa_rc.vvp
    exit $?
    ;;
  --ext-iverilog|ext-iverilog)
    cd "$ROOT" || exit 1
    mkdir -p ip/nexa_rc/sim/build
    iverilog -g2005 -Wall \
      -o ip/nexa_rc/sim/build/tb_nexa_rc_ext.vvp \
      -f ip/nexa_rc/nexa_rc.f \
      ip/nexa_rc/tb/tb_nexa_rc_ext.v || exit 1
    vvp -n ip/nexa_rc/sim/build/tb_nexa_rc_ext.vvp
    exit $?
    ;;
  --batch|batch)
    VSIM="$(find_vsim)"
    [ -n "$VSIM" ] || { echo "ERROR: QuestaSim (vsim) not found."; exit 1; }
    "$VSIM" -c -do "do run_sim.do; quit -f"
    exit $?
    ;;
  --ext|ext)
    VSIM="$(find_vsim)"
    [ -n "$VSIM" ] || { echo "ERROR: QuestaSim (vsim) not found."; exit 1; }
    "$VSIM" -c -do "do run_sim_ext.do; quit -f"
    exit $?
    ;;
  *)
    VSIM="$(find_vsim)"
    if [ -z "$VSIM" ]; then
        echo "ERROR: QuestaSim (vsim) not found in PATH or default Quartus path."
        read -r -p "Press Enter to close..."
        exit 1
    fi
    "$VSIM" -gui -do run_sim.do
    echo ""
    echo "QuestaSim has exited."
    read -r -p "Press Enter to close..."
    ;;
esac
