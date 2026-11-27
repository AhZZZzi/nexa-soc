#!/bin/bash

echo "=========================================="
echo "Launching QuestaSim for NEXA-SoC"
echo "=========================================="

# Check WSL
if ! grep -qi microsoft /proc/version 2>/dev/null; then
    echo "ERROR: Please run this script inside WSL."
    echo "Do not run it using Git Bash."
    read -p "Press Enter to exit..."
    exit 1
fi

# Enter project root
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"

cd "$ROOT" || exit 1

echo
echo "Project directory:"
pwd

# QuestaSim location
QUESTA_EXE="/mnt/c/altera_lite/25.1std/questa_fse/win64/vsim.exe"

if [ ! -f "$QUESTA_EXE" ]; then
    echo "ERROR: QuestaSim not found:"
    echo "$QUESTA_EXE"
    read -p "Press Enter to exit..."
    exit 1
fi

# Check simulation files
if [ ! -f "soc/sim/run_sim.do" ]; then
    echo "ERROR: run_sim.do not found."
    read -p "Press Enter to exit..."
    exit 1
fi

if [ ! -f "soc/nexa_soc_tb.f" ]; then
    echo "ERROR: soc/nexa_soc_tb.f not found."
    read -p "Press Enter to exit..."
    exit 1
fi

echo
echo "Starting QuestaSim..."
echo

WIN_ROOT="$(wslpath -w "$ROOT")"
WIN_DO="$(wslpath -m "$ROOT/soc/sim/run_sim.do")"

"$QUESTA_EXE" -gui \
    -do "cd {$WIN_ROOT}; do {$WIN_DO}"

STATUS=$?

echo
echo "QuestaSim exited with status: $STATUS"

read -p "Press Enter to exit..."
exit "$STATUS"
