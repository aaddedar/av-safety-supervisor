"""Simple longitudinal model: ego car follows a lead car that brakes hard.

Used before CARLA is set up, and in CI. Same interface as carla_bridge.CarlaPlant,
so run_loop.py works with either.
"""
from dataclasses import dataclass

MAX_DECEL = 9.0  # m/s^2 at 100 % brake


@dataclass
class Scenario:
    ego_speed: float = 20.0        # m/s (72 km/h)
    lead_speed: float = 20.0       # m/s
    initial_gap: float = 40.0      # m, bumper to bumper
    lead_brake_time: float = 3.0   # s, when the lead car starts braking
    lead_decel: float = 6.0        # m/s^2
    duration: float = 15.0         # s


class Plant:
    def __init__(self, scenario: Scenario = Scenario(), dt: float = 0.01):
        self.sc = scenario
        self.dt = dt
        self.t = 0.0
        self.ego_pos = 0.0
        self.ego_speed = scenario.ego_speed
        self.ego_accel = 0.0
        self.lead_pos = scenario.initial_gap
        self.lead_speed = scenario.lead_speed
        self.collided = False

    @property
    def gap(self) -> float:
        return self.lead_pos - self.ego_pos

    @property
    def done(self) -> bool:
        stopped = self.ego_speed == 0.0 and self.lead_speed == 0.0
        return self.collided or stopped or self.t >= self.sc.duration

    def step(self, brake_pct: float) -> None:
        dt = self.dt
        # Lead car
        if self.t >= self.sc.lead_brake_time:
            self.lead_speed = max(0.0, self.lead_speed - self.sc.lead_decel * dt)
        self.lead_pos += self.lead_speed * dt
        # Ego car: holds speed unless braking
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
