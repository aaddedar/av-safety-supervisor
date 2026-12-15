#!/usr/bin/env bash
# Creates the two virtual CAN buses used by the demo and loads ISO-TP for UDS:
#   vcan0: AEB function + perception -> fault injector
#   vcan1: fault injector -> safety ECU -> plant, and UDS (0x7E0/0x7E8)
set -euo pipefail

sudo modprobe vcan
sudo modprobe can-isotp 2>/dev/null || echo "warning: can-isotp module not available, UDS will be disabled"
for dev in vcan0 vcan1; do
  if ! ip link show "$dev" >/dev/null 2>&1; then
    sudo ip link add dev "$dev" type vcan
  fi
  sudo ip link set up "$dev"
  echo "$dev is up"
done
