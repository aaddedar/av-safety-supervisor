"""The 'doer': a simple time-to-collision (TTC) based emergency braking function.

Deliberately simple. The point of this project is the safety layer around it, not the AEB itself.
"""

# (TTC threshold in s, brake request in %), checked from most to least severe
STAGES = [(1.2, 100.0), (1.8, 60.0), (2.5, 30.0)]
TTC_NONE = 655.35  # max value the DBC signal can carry


def time_to_collision(gap: float, ego_speed: float, lead_speed: float) -> float:
    closing = ego_speed - lead_speed
    if closing <= 0.0:
        return TTC_NONE
    return min(TTC_NONE, max(0.0, gap) / closing)


class AEB:
    def __init__(self):
        self.latched = False  # once braking starts, hold until the car stops

    def update(self, gap: float, ego_speed: float, lead_speed: float):
        """Returns (brake_pct, active, ttc)."""
        ttc = time_to_collision(gap, ego_speed, lead_speed)
        brake = 0.0
        for threshold, pct in STAGES:
            if ttc < threshold:
                brake = pct
                break
        if brake > 0.0:
            self.latched = True
        if self.latched and ego_speed > 0.0:
            brake = max(brake, STAGES[-1][1])
        if ego_speed == 0.0:
            self.latched = False
        return brake, brake > 0.0, ttc
