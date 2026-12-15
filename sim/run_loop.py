"""Live closed loop over real (virtual) CAN, in real time:

  plant/CARLA + AEB ──AEB_BrakeRequest, PerceptionStatus──► vcan0 ──► fault injector ──► vcan1
  vcan1 ──► C++ safety ECU ──Brake_Actuation──► vcan1 ──► plant/CARLA
  plant ──VehicleState──► vcan1

--direct skips CAN and the ECU (AEB straight to the plant).
For fast, deterministic runs of every scenario use sim/sil.py instead.
"""
import argparse
import csv
import time
from pathlib import Path

from sim import e2e, messages, scenarios
from sim.aeb import AEB
from sim.plant import Plant

CYCLE = 0.01  # s


def run_direct(plant, aeb=None):
    """No CAN, no ECU. Returns a result dict."""
    aeb, min_gap = aeb or AEB(), plant.gap
    while not plant.done:
        brake, _, _ = aeb.update(plant.gap, plant.ego_speed, plant.lead_speed, plant.lead_valid, plant.t)
        plant.step(brake)
        min_gap = min(min_gap, plant.gap)
    return {"collided": plant.collided, "min_gap": min_gap, "t_end": plant.t}


def run_can(plant, aeb, req_channel="vcan0", ecu_channel="vcan1", log_path=None, interface="socketcan"):
    import can

    req_bus = can.Bus(interface=interface, channel=req_channel)
    ecu_bus = can.Bus(interface=interface, channel=ecu_channel,
                      can_filters=[{"can_id": messages.BRAKE_ACT.frame_id, "can_mask": 0x7FF}])
    protect_req = e2e.Protector(messages.AEB_REQ.frame_id)
    protect_perc = e2e.Protector(messages.PERCEPTION.frame_id)
    protect_state = e2e.Protector(messages.VEH_STATE.frame_id)

    def send(bus, msg, protector, payload):
        bus.send(can.Message(arbitration_id=msg.frame_id, is_extended_id=False, data=protector(payload)))

    act = {"BrakeCmd": 0.0, "SafetyState": 0, "FaultFlags": 0, "SupervisorOverride": 0, "OddExit": 0, "SensorFault": 0}
    min_gap, rows = plant.gap, []
    next_tick = time.monotonic()
    try:
        while not plant.done:
            brake_req, active, ttc = aeb.update(plant.gap, plant.ego_speed, plant.lead_speed, plant.lead_valid, plant.t)
            send(req_bus, messages.AEB_REQ, protect_req, messages.encode_aeb_request(brake_req, active, ttc))
            send(req_bus, messages.PERCEPTION, protect_perc, messages.encode_perception(
                plant.lead_valid, plant.gap, plant.ego_speed - plant.lead_speed,
                plant.visibility, plant.camera_ok, plant.lidar_ok))
            send(ecu_bus, messages.VEH_STATE, protect_state, messages.encode_vehicle_state(plant.ego_speed, plant.ego_accel))

            # Keep the newest command from the ECU. The plant trusts it: checking is the ECU's job.
            while (msg := ecu_bus.recv(timeout=0)) is not None:
                act = messages.decode_brake_actuation(bytes(msg.data))

            plant.step(act["BrakeCmd"])
            min_gap = min(min_gap, plant.gap)
            rows.append([round(plant.t, 3), round(plant.ego_speed, 3), round(plant.gap, 3), round(ttc, 2),
                         brake_req, act["BrakeCmd"], act["SafetyState"], act["FaultFlags"],
                         act["SupervisorOverride"], act["OddExit"], act["SensorFault"]])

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
            w.writerow(["t", "ego_speed", "gap", "ttc", "brake_req", "brake_cmd", "safety_state", "fault_flags",
                        "override", "odd_exit", "sensor_fault"])
            w.writerows(rows)
    return {"collided": plant.collided, "min_gap": min_gap, "t_end": plant.t,
            "state": messages.SAFETY_STATES.get(act["SafetyState"], "?")}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenario", default="nominal", help=f"one of: {', '.join(scenarios.SCENARIOS)}")
    ap.add_argument("--direct", action="store_true", help="no CAN, no ECU")
    ap.add_argument("--carla", action="store_true", help="use CARLA instead of the simple plant")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--req-channel", default="vcan0")
    ap.add_argument("--ecu-channel", default="vcan1")
    ap.add_argument("--log", default=None, help="CSV log path")
    args = ap.parse_args()

    spec = scenarios.get(args.scenario)
    if args.carla:
        from sim.carla_bridge import CarlaPlant
        plant = CarlaPlant(spec.scenario(), host=args.host, dt=CYCLE)
    else:
        plant = Plant(spec.scenario(), dt=CYCLE)
    aeb = AEB(stuck_from=scenarios.FAULT_START if spec.doer_stuck else None)

    if args.direct:
        result = run_direct(plant, aeb)
        state = "-"
    else:
        result = run_can(plant, aeb, args.req_channel, args.ecu_channel, args.log)
        state = result["state"]
    verdict = "COLLISION" if result["collided"] else "no collision"
    print(f"[run_loop] {args.scenario}: {verdict} | min gap {result['min_gap']:.2f} m | "
          f"ended at t={result['t_end']:.2f} s | final state {state}")


if __name__ == "__main__":
    main()
