"""Closed loop: plant (or CARLA) + AEB -> CAN -> safety ECU -> CAN -> plant.

Every 10 ms:
  1. AEB computes a brake request and sends AEB_BrakeRequest (E2E-protected) on vcan0
     (the fault injector forwards it to vcan1).
  2. The plant sends VehicleState on vcan1.
  3. The latest Brake_Actuation from the safety ECU (vcan1) is applied to the plant.

--direct skips CAN and the ECU completely (brake request goes straight to the plant).
Use it to check the AEB alone, and as the baseline in reports.
"""
import argparse
import csv
import time
from pathlib import Path

from sim import e2e, messages
from sim.aeb import AEB
from sim.plant import Plant, Scenario

CYCLE = 0.01  # s


def run_direct(plant):
    """No CAN, no ECU. Returns a result dict."""
    aeb, min_gap = AEB(), plant.gap
    while not plant.done:
        brake, _, _ = aeb.update(plant.gap, plant.ego_speed, plant.lead_speed)
        plant.step(brake)
        min_gap = min(min_gap, plant.gap)
    return {"collided": plant.collided, "min_gap": min_gap, "t_end": plant.t}


def run_can(plant, req_channel, ecu_channel, log_path=None, interface="socketcan"):
    import can

    req_bus = can.Bus(interface=interface, channel=req_channel)
    ecu_bus = can.Bus(interface=interface, channel=ecu_channel,
                      can_filters=[{"can_id": messages.BRAKE_ACT.frame_id, "can_mask": 0x7FF}])
    protect_req = e2e.Protector(messages.AEB_REQ.frame_id)
    protect_state = e2e.Protector(messages.VEH_STATE.frame_id)

    aeb = AEB()
    brake_cmd, state, flags = 0.0, 0, 0
    min_gap, rows = plant.gap, []
    next_tick = time.monotonic()
    try:
        while not plant.done:
            brake_req, active, ttc = aeb.update(plant.gap, plant.ego_speed, plant.lead_speed)
            req_bus.send(can.Message(arbitration_id=messages.AEB_REQ.frame_id, is_extended_id=False,
                                     data=protect_req(messages.encode_aeb_request(brake_req, active, ttc))))
            ecu_bus.send(can.Message(arbitration_id=messages.VEH_STATE.frame_id, is_extended_id=False,
                                     data=protect_state(messages.encode_vehicle_state(plant.ego_speed, plant.ego_accel))))

            # Drain everything the ECU sent; keep the newest command.
            # The plant trusts the ECU output as-is: checking it is the ECU's job.
            while (msg := ecu_bus.recv(timeout=0)) is not None:
                act = messages.decode_brake_actuation(bytes(msg.data))
                brake_cmd, state, flags = act["BrakeCmd"], act["SafetyState"], act["FaultFlags"]

            plant.step(brake_cmd)
            min_gap = min(min_gap, plant.gap)
            rows.append([round(plant.t, 3), round(plant.ego_speed, 3), round(plant.gap, 3),
                         round(ttc, 2), brake_req, brake_cmd, state, flags])

            next_tick += CYCLE
            time.sleep(max(0.0, next_tick - time.monotonic()))
    finally:
        req_bus.shutdown()
        ecu_bus.shutdown()
        plant.close()

    if log_path:
        Path(log_path).parent.mkdir(parents=True, exist_ok=True)
        with open(log_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "ego_speed", "gap", "ttc", "brake_req", "brake_cmd", "safety_state", "fault_flags"])
            w.writerows(rows)
    return {"collided": plant.collided, "min_gap": min_gap, "t_end": plant.t}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--direct", action="store_true", help="no CAN, no ECU")
    ap.add_argument("--carla", action="store_true", help="use CARLA instead of the simple plant")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--req-channel", default="vcan0")
    ap.add_argument("--ecu-channel", default="vcan1")
    ap.add_argument("--log", default=None, help="CSV log path")
    args = ap.parse_args()

    if args.carla:
        from sim.carla_bridge import CarlaPlant
        plant = CarlaPlant(Scenario(), host=args.host, dt=CYCLE)
    else:
        plant = Plant(Scenario(), dt=CYCLE)

    result = run_direct(plant) if args.direct else run_can(plant, args.req_channel, args.ecu_channel, args.log)
    verdict = "COLLISION" if result["collided"] else "no collision"
    print(f"[run_loop] {verdict} | min gap {result['min_gap']:.2f} m | ended at t={result['t_end']:.2f} s")


if __name__ == "__main__":
    main()
