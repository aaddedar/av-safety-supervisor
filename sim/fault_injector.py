"""Fault-injecting CAN gateway: forwards AEB_BrakeRequest and PerceptionStatus from vcan0 to vcan1,
and breaks one of them on purpose.

Faults (applied to one message, only inside the fault window):
  none     forward unchanged
  drop     drop each frame with probability --prob
  freeze   keep re-sending the last frame from before the fault (frozen counter and data)
  corrupt  flip one bit in byte 2, CRC not updated
  delay    forward each frame --delay-ms late
  silence  forward nothing (sender "dead")

Run with a named scenario (see sim/scenarios.py):
  python3 -m sim.fault_injector --scenario aeb_silence
or by hand:
  python3 -m sim.fault_injector --fault freeze --target perception --start 2.0
"""
import argparse
import heapq
import random
import time

AEB_ID = 0x100
PERCEPTION_ID = 0x210
TARGET_IDS = {"aeb": AEB_ID, "perception": PERCEPTION_ID}
FAULTS = ("none", "drop", "freeze", "corrupt", "delay", "silence")


class FaultModel:
    """Pure logic, no CAN: easy to unit-test. apply() returns [(release_time, payload), ...]."""

    def __init__(self, fault="none", start=0.0, duration=float("inf"),
                 prob=0.5, delay_ms=200.0, seed=1):
        if fault not in FAULTS:
            raise ValueError(f"unknown fault {fault!r}, choose from {FAULTS}")
        self.fault = fault
        self.start = start
        self.end = start + duration
        self.prob = prob
        self.delay = delay_ms / 1000.0
        self.rng = random.Random(seed)
        self.last_good = None

    def active(self, t: float) -> bool:
        return self.start <= t < self.end

    def apply(self, payload: bytes, t: float):
        if not self.active(t) or self.fault == "none":
            self.last_good = payload
            return [(t, payload)]
        if self.fault == "drop":
            return [] if self.rng.random() < self.prob else [(t, payload)]
        if self.fault == "freeze":
            return [(t, self.last_good if self.last_good is not None else payload)]
        if self.fault == "corrupt":
            data = bytearray(payload)
            data[2] ^= 0x40
            return [(t, bytes(data))]
        if self.fault == "delay":
            return [(t + self.delay, payload)]
        return []  # silence


def main():
    import can  # imported here so the unit tests don't need python-can

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenario", help="named scenario from sim/scenarios.py (overrides --fault/--target)")
    ap.add_argument("--fault", choices=FAULTS, default="none")
    ap.add_argument("--target", choices=TARGET_IDS, default="aeb")
    ap.add_argument("--start", type=float, default=None, help="seconds after the first frame")
    ap.add_argument("--duration", type=float, default=float("inf"))
    ap.add_argument("--prob", type=float, default=0.5)
    ap.add_argument("--delay-ms", type=float, default=200.0)
    ap.add_argument("--src", default="vcan0")
    ap.add_argument("--dst", default="vcan1")
    args = ap.parse_args()

    fault, target, start = args.fault, args.target, args.start
    if args.scenario:
        from sim import scenarios
        spec = scenarios.get(args.scenario)
        fault, target = (spec.comm_fault, spec.target) if spec.target else ("none", "aeb")
        start = scenarios.FAULT_START if start is None else start
    start = 2.0 if start is None else start

    models = {cid: FaultModel(fault if tid == target else "none", start, args.duration, args.prob, args.delay_ms)
              for tid, cid in TARGET_IDS.items()}
    filters = [{"can_id": cid, "can_mask": 0x7FF} for cid in TARGET_IDS.values()]
    src = can.Bus(interface="socketcan", channel=args.src, can_filters=filters)
    dst = can.Bus(interface="socketcan", channel=args.dst)
    queue, seq, t0 = [], 0, None
    print(f"[injector] {args.src} -> {args.dst}, fault={fault} on {target}, start={start}s", flush=True)
    try:
        while True:
            msg = src.recv(timeout=0.001)
            now = time.monotonic()
            if msg is not None:
                t0 = now if t0 is None else t0
                for release, data in models[msg.arbitration_id].apply(bytes(msg.data), now - t0):
                    heapq.heappush(queue, (t0 + release, seq, msg.arbitration_id, data))
                    seq += 1
            while queue and queue[0][0] <= now:
                _, _, cid, data = heapq.heappop(queue)
                dst.send(can.Message(arbitration_id=cid, data=data, is_extended_id=False))
    except KeyboardInterrupt:
        pass
    finally:
        src.shutdown()
        dst.shutdown()


if __name__ == "__main__":
    main()
