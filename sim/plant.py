"""Simple longitudinal model: ego car follows a lead car that brakes hard.

Used before CARLA is set up, in CI and in the SIL runner. Same interface as
carla_bridge.CarlaPlant, so run_loop.py works with either.

Besides the two cars it models what the sensors report: visibility (fog), camera and
LiDAR health, and whether the lead car is detected at all.
"""
from dataclasses import dataclass
from typing import Optional

MAX_DECEL = 9.0          # m/s^2 at 100 % brake
SENSOR_RANGE = 150.0     # m, maximum detection range in clear weather
CLEAR_VISIBILITY = 200.0 # m


@dataclass
class Scenario:
    ego_speed: float = 20.0        # m/s (72 km/h)
    lead_speed: float = 20.0       # m/s
    initial_gap: float = 40.0      # m, bumper to bumper
    lead_brake_time: float = 3.0   # s, when the lead car starts braking
    lead_decel: float = 6.0        # m/s^2
    duration: float = 15.0         # s
    fog_time: Optional[float] = None       # s, visibility drops at this time
    fog_visibility: float = 30.0           # m
    camera_fail_time: Optional[float] = None
    lidar_fail_time: Optional[float] = None


class Plant:
    def __init__(self, scenario: Scenario = None, dt: float = 0.01):
        self.sc = scenario or Scenario()
        self.dt = dt
        self.t = 0.0
        self.ego_pos = 0.0
        self.ego_speed = self.sc.ego_speed
        self.ego_accel = 0.0
        self.lead_pos = self.sc.initial_gap
        self.lead_speed = self.sc.lead_speed
        self.collided = False

    # ---- vehicle state ----
    @property
    def gap(self) -> float:
        return self.lead_pos - self.ego_pos

    @property
    def done(self) -> bool:
        stopped = self.ego_speed == 0.0 and self.lead_speed == 0.0
        return self.collided or stopped or self.t >= self.sc.duration

    # ---- what the sensors report ----
    @property
    def visibility(self) -> float:
        fog = self.sc.fog_time is not None and self.t >= self.sc.fog_time
        return self.sc.fog_visibility if fog else CLEAR_VISIBILITY

    @property
    def camera_ok(self) -> bool:
        return self.sc.camera_fail_time is None or self.t < self.sc.camera_fail_time

    @property
    def lidar_ok(self) -> bool:
        return self.sc.lidar_fail_time is None or self.t < self.sc.lidar_fail_time

    @property
    def lead_valid(self) -> bool:
        """Lead car detected: within sensor range, not hidden by fog, and at least one sensor works."""
        return self.gap <= min(SENSOR_RANGE, self.visibility) and (self.camera_ok or self.lidar_ok)

    def step(self, brake_pct: float) -> None:
        dt = self.dt
        if self.t >= self.sc.lead_brake_time:
            self.lead_speed = max(0.0, self.lead_speed - self.sc.lead_decel * dt)
        self.lead_pos += self.lead_speed * dt
        self.ego_accel = -MAX_DECEL * max(0.0, min(100.0, brake_pct)) / 100.0
        self.ego_speed = max(0.0, self.ego_speed + self.ego_accel * dt)
        if self.ego_speed == 0.0:
            self.ego_accel = 0.0
        self.ego_pos += self.ego_speed * dt
        self.t += dt
        if self.gap <= 0.0:
            self.collided = True

    def close(self) -> None:
        pass
