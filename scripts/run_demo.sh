#!/usr/bin/env bash
# Runs one scenario on the live virtual-CAN loop, in real time:
#   plant + AEB (Python) -> vcan0 -> fault injector -> vcan1 -> safety ECU (C++) -> vcan1 -> plant
#
# Usage: scripts/run_demo.sh [scenario]      (default: nominal)
# List scenarios: python3 -c "from sim.scenarios import SCENARIOS; print(*SCENARIOS)"
set -euo pipefail
cd "$(dirname "$0")/.."

SCENARIO="${1:-nominal}"

[ -x ecu/build/safety_ecu ] || { echo "Build the ECU first: cmake -S ecu -B ecu/build && cmake --build ecu/build"; exit 1; }

ecu/build/safety_ecu vcan1 & ECU_PID=$!
python3 -m sim.fault_injector --scenario "$SCENARIO" & INJ_PID=$!
trap 'kill $ECU_PID $INJ_PID 2>/dev/null || true' EXIT

sleep 0.5
python3 -m sim.run_loop --scenario "$SCENARIO" --log "logs/run_${SCENARIO}.csv"
