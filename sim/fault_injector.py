"""Fault-injecting CAN gateway: forwards AEB_BrakeRequest from vcan0 to vcan1 and breaks it on purpose.

Faults (applied only to AEB_BrakeRequest, only inside the fault window):
  none     forward unchanged
  drop     drop each frame with probability --prob
  freeze   keep re-sending the last frame from before the fault (frozen counter and data)
  corrupt  flip one bit in the brake request byte, CRC not updated
  delay    forward each frame --delay-ms late
  silence  forward nothing (sender "dead")

Run: python3 -m sim.fault_injector --fault silence --start 3.0 --duration 2.0
"""
import argparse
import heapq
import random
import time

AEB_ID = 0x100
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
            data[2] ^= 0x40  # brake request byte
            return [(t, bytes(data))]
        if self.fault == "delay":
            return [(t + self.delay, payload)]
        return []  # silence


def main():
    import can  # imported here so the unit tests don't need python-can

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fault", choices=FAULTS, default="none")
    ap.add_argument("--start", type=float, default=3.0, help="seconds after first frame")
    ap.add_argument("--duration", type=float, default=float("inf"))
    ap.add_argument("--prob", type=float, default=0.5)
    ap.add_argument("--delay-ms", type=float, default=200.0)
    ap.add_argument("--src", default="vcan0")
    ap.add_argument("--dst", default="vcan1")
    args = ap.parse_args()

    model = FaultModel(args.fault, args.start, args.duration, args.prob, args.delay_ms)
    src = can.Bus(interface="socketcan", channel=args.src, can_filters=[{"can_id": AEB_ID, "can_mask": 0x7FF}])
    dst = can.Bus(interface="socketcan", channel=args.dst)
    queue, seq, t0 = [], 0, None
    print(f"[injector] {args.src} -> {args.dst}, fault={args.fault} start={args.start}s", flush=True)
    try:
        while True:
            msg = src.recv(timeout=0.001)
            now = time.monotonic()
            if msg is not None:
                t0 = now if t0 is None else t0
                for release, data in model.apply(bytes(msg.data), now - t0):
                    heapq.heappush(queue, (t0 + release, seq, data))
                    seq += 1
            while queue and queue[0][0] <= now:
                _, _, data = heapq.heappop(queue)
                dst.send(can.Message(arbitration_id=AEB_ID, data=data, is_extended_id=False))
    except KeyboardInterrupt:
        pass
    finally:
        src.shutdown()
        dst.shutdown()


if __name__ == "__main__":
    main()
