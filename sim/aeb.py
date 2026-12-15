"""The 'doer': emergency braking function based on time-to-collision and required deceleration.

Deliberately simple. The point of this project is the safety layer around it, not the AEB itself.

How it works:
  1. TTC = gap / closing speed decides WHETHER to brake (only when TTC < TTC_ACTIVATE).
  2. The required deceleration decides HOW HARD: enough to cancel the closing speed before the
     gap shrinks to STANDSTILL_GAP, plus whatever the lead vehicle is decelerating.
"""

MAX_DECEL = 9.0        # m/s^2 at 100 % brake (same vehicle model as the plant)
TTC_ACTIVATE = 4.0     # s
STANDSTILL_GAP = 3.0   # m to keep when stopped
GAIN = 1.25            # brake 25 % harder than the bare minimum
MIN_BRAKE = 20.0       # % once activated
TTC_NONE = 655.35      # max value the DBC signal can carry


def time_to_collision(gap: float, ego_speed: float, lead_speed: float) -> float:
    closing = ego_speed - lead_speed
    if closing <= 0.0:
        return TTC_NONE
    return min(TTC_NONE, max(0.0, gap) / closing)


class AEB:
    def __init__(self, stuck_from: float = None, dt: float = 0.01):
        self.latched = 0.0            # once braking starts, never release below this until stopped
        self.stuck_from = stuck_from  # fault injection: software bug, output stuck at 0 %
        self.dt = dt
        self._last_lead_speed = None
        self._lead_decel = 0.0

    def update(self, gap: float, ego_speed: float, lead_speed: float, lead_valid: bool = True, t: float = 0.0):
        """Returns (brake_pct, active, ttc). Without a detected lead there is nothing to brake for."""
        if lead_valid and self._last_lead_speed is not None:
            decel = max(0.0, (self._last_lead_speed - lead_speed) / self.dt)
            self._lead_decel += 0.2 * (decel - self._lead_decel)
        self._last_lead_speed = lead_speed if lead_valid else None

        ttc = time_to_collision(gap, ego_speed, lead_speed) if lead_valid else TTC_NONE
        brake = 0.0
        if lead_valid and ttc < TTC_ACTIVATE:
            closing = ego_speed - lead_speed
            required = closing ** 2 / (2.0 * max(0.5, gap - STANDSTILL_GAP)) + self._lead_decel
            brake = min(100.0, max(MIN_BRAKE, required / MAX_DECEL * 100.0 * GAIN))

        if ego_speed <= 0.0:
            self.latched = 0.0
        else:
            self.latched = max(self.latched, brake)
            brake = self.latched

        if self.stuck_from is not None and t >= self.stuck_from:
            return 0.0, False, ttc  # the bug: frames stay valid, but the request is wrong
        return brake, brake > 0.0, ttc
