import math

import numpy as np


def step(angle, elapsed, yaw, last_yaw, travel):
    travel += math.remainder(yaw - last_yaw, math.tau)
    error = angle - travel
    if abs(error) < 0.04:
        return 0., travel, "angle reached"
    if elapsed >= 2 + 4 * abs(angle):
        return 0., travel, "turn timeout"
    return float(np.clip(2 * error, -0.5, 0.5)), travel, ""
