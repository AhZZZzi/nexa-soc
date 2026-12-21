#!/bin/bash
# NEXA-SoC | run_openlane2.sh
# Run OpenLane 2 (Docker ghcr.io/efabless/openlane2:2.3.10) macro P&R for one IP block.
# Usage:
#   scripts/run_openlane2.sh <block_name> [extra openlane args...]
# Examples:
#   scripts/run_openlane2.sh nexa_crc
#   scripts/run_openlane2.sh nexa_gpio --to Yosys.Synthesis
set -euo pipefail

cd "$(dirname "$0")/.."

if [ $# -lt 1 ]; then
    echo "Usage: $0 <block_name> [extra openlane args...]"
    echo "Available blocks:"
    ls -d ip/*/openlane/config.json | awk -F/ '{print "  " $2}'
    exit 1
fi

BLK="$1"
shift
CFG="ip/${BLK}/openlane/config.json"

if [ ! -f "$CFG" ]; then
    echo "ERROR: Missing $CFG"
    exit 1
fi

PDK_DIR="${PDK_ROOT:-$HOME/.volare}"
if [ ! -d "$PDK_DIR/sky130A" ]; then
    echo "ERROR: Sky130A PDK not found in $PDK_DIR"
    exit 1
fi

docker run --rm \
    -v "$(pwd):/work" \
    -v "${PDK_DIR}:/volare:ro" \
    -e PDK_ROOT=/volare \
    -e PDK=sky130A \
    ghcr.io/efabless/openlane2:2.3.10 \
    openlane "/work/${CFG}" "$@"
