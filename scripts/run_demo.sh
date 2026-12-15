#!/usr/bin/env bash
# Runs the full loop without CARLA:
#   plant + AEB (Python) -> vcan0 -> fault injector -> vcan1 -> safety ECU (C++) -> vcan1 -> plant
#
# Usage: scripts/run_demo.sh [fault] [extra fault_injector args]
#   fault: none | drop | freeze | corrupt | delay | silence   (default: none)
# Example: scripts/run_demo.sh silence --start 3.0
set -euo pipefail
cd "$(dirname "$0")/.."

FAULT="${1:-none}"; shift || true

[ -x ecu/build/safety_ecu ] || { echo "Build the ECU first: cmake -S ecu -B ecu/build && cmake --build ecu/build"; exit 1; }

ecu/build/safety_ecu vcan1 & ECU_PID=$!
python3 -m sim.fault_injector --fault "$FAULT" "$@" & INJ_PID=$!
trap 'kill $ECU_PID $INJ_PID 2>/dev/null || true' EXIT

sleep 0.5
python3 -m sim.run_loop --log "logs/run_${FAULT}.csv"
