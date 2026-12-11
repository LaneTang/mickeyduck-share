"""Simulation counterpart of duck_executor/primitives/policy/turn.py."""
import math


def step(angle, elapsed, yaw, last_yaw, travel):
    travel += math.remainder(yaw-last_yaw, math.tau)
    error = angle-travel
    if abs(error) < .04:
        return 0., travel, "angle reached"
    if elapsed >= 2+4*abs(angle):
        return 0., travel, "turn timeout"
    return max(-.5, min(.5, 2*error)), travel, ""
