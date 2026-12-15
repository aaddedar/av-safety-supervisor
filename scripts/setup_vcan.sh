#!/usr/bin/env bash
# Creates the two virtual CAN buses used by the demo:
#   vcan0: AEB function -> fault injector
#   vcan1: fault injector -> safety ECU -> plant
set -euo pipefail

sudo modprobe vcan
for dev in vcan0 vcan1; do
  if ! ip link show "$dev" >/dev/null 2>&1; then
    sudo ip link add dev "$dev" type vcan
  fi
  sudo ip link set up "$dev"
  echo "$dev is up"
done
