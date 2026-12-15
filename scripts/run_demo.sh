#!/usr/bin/env bash
# Runs one scenario on the live virtual-CAN loop, in real time:
#   plant + AEB (Python) -> vcan0 -> fault injector -> vcan1 -> safety ECU (C++) -> vcan1 -> plant
#
# Start order matters: the senders must already be running when the ECU starts, otherwise the
# ECU's 200 ms startup timeout correctly latches SAFE_STOP before the scenario begins.
#
# Usage: scripts/run_demo.sh [scenario]      (default: nominal)
set -euo pipefail
cd "$(dirname "$0")/.."

SCENARIO="${1:-nominal}"
[ -x ecu/build/safety_ecu ] || { echo "Build the ECU first: cmake -S ecu -B ecu/build && cmake --build ecu/build"; exit 1; }

python3 -m sim.fault_injector --scenario "$SCENARIO" & INJ_PID=$!
python3 -m sim.run_loop --scenario "$SCENARIO" --log "logs/run_${SCENARIO}.csv" & LOOP_PID=$!
trap 'kill $INJ_PID ${ECU_PID:-} 2>/dev/null || true' EXIT

# Wait until the first AEB frame is on the bus, then start the ECU.
timeout 5 candump -n 1 vcan1,100:7FF >/dev/null
ecu/build/safety_ecu vcan1 & ECU_PID=$!

wait $LOOP_PID
