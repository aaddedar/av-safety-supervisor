"""All test scenarios in one place. Used by the SIL runner, the live CAN loop and the fault injector.

Base situation: ego and lead at 72 km/h, 40 m apart. The lead brakes at 6 m/s^2 at t = 3 s.
Every fault starts at t = 2 s, i.e. one second BEFORE the emergency.
"""
from dataclasses import dataclass, field
from typing import Optional

from sim.plant import Scenario

FAULT_START = 2.0


@dataclass(frozen=True)
class FaultSpec:
    name: str
    description: str
    category: str                      # comm | doer | odd | sensor | none
    target: Optional[str] = None       # 'aeb' or 'perception' for communication faults
    comm_fault: str = "none"           # fault_injector.FaultModel mode
    doer_stuck: bool = False           # AEB software bug: requests 0 % brake from FAULT_START
    world: dict = field(default_factory=dict)  # Scenario overrides (fog, sensor failure)

    def scenario(self) -> Scenario:
        return Scenario(**self.world)


SCENARIOS = {s.name: s for s in [
    FaultSpec("nominal", "No fault", "none"),
    FaultSpec("aeb_drop", "50 % of AEB frames lost", "comm", "aeb", "drop"),
    FaultSpec("aeb_freeze", "AEB frame frozen (same counter and data repeated)", "comm", "aeb", "freeze"),
    FaultSpec("aeb_corrupt", "Bit flip in AEB brake request, CRC not updated", "comm", "aeb", "corrupt"),
    FaultSpec("aeb_delay", "AEB frames arrive 200 ms late", "comm", "aeb", "delay"),
    FaultSpec("aeb_silence", "AEB stops sending (ECU crash / bus-off)", "comm", "aeb", "silence"),
    FaultSpec("perception_freeze", "Perception frame frozen", "comm", "perception", "freeze"),
    FaultSpec("perception_silence", "Perception stops sending", "comm", "perception", "silence"),
    FaultSpec("doer_stuck", "AEB software bug: valid frames, but always 0 % brake", "doer", doer_stuck=True),
    FaultSpec("fog", "Visibility drops to 30 m (outside the ODD)", "odd",
              world={"fog_time": FAULT_START, "fog_visibility": 30.0}),
    FaultSpec("camera_fail", "Camera fails", "sensor", world={"camera_fail_time": FAULT_START}),
]}


def get(name: str) -> FaultSpec:
    if name not in SCENARIOS:
        raise SystemExit(f"unknown scenario {name!r}. Choose from: {', '.join(SCENARIOS)}")
    return SCENARIOS[name]
