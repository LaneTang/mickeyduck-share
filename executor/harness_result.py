"""Shared primitive result fields and conservative sensor stillness."""
import math


def result(status, *, delta_yaw_rad=0., distance_estimate_m=None, tilt_deg=None,
           fell=False, voltage=None, reason="", **extra):
    return dict(status=status, delta_yaw_rad=delta_yaw_rad, distance_estimate_m=distance_estimate_m,
                tilt_deg=tilt_deg, fell=fell, voltage=voltage, reason=reason, **extra)


class Stillness:
    """Encoder/gyro stillness proxy, never a ground-truth translation measurement."""
    def __init__(self):
        self.since = None
        self.last = None

    def update(self, timestamp, joint_velocity, angular_velocity):
        stable = (len(joint_velocity) > 0 and len(angular_velocity) == 3
                  and all(math.isfinite(v) and abs(v) < .05 for v in joint_velocity)
                  and all(math.isfinite(v) and abs(v) < .1 for v in angular_velocity))
        if not stable or self.last is None or timestamp-self.last > .15:
            self.since = timestamp if stable else None
        self.last = timestamp
        return 0. if self.since is None else timestamp-self.since
