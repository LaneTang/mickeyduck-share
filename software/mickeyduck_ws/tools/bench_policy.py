"""Time a 50 Hz stand command through duck_core's three fake buses and fake IMU."""

import argparse
import time

import numpy as np

from duck_core.adapters.fake_bus import FakeServoBus
from duck_core.adapters.fake_imu import FakeImu
from duck_core.joint_map import JOINTS, ids_by_bus
from duck_core.robot import Robot
from duck_executor.policy_runtime import PolicyRuntime


def measure(model, ticks):
    policy = PolicyRuntime(model)
    imu = FakeImu()
    robot = Robot({bus: FakeServoBus(bus, ids) for bus, ids in ids_by_bus().items()})
    names = [joint.name for joint in JOINTS]
    period = 0.02
    costs = []
    misses = 0
    try:
        robot.set_torque(True)
        previous = robot.read().positions
        last_sample = time.perf_counter()
        first_release = last_sample + period
        for tick in range(ticks):
            release = first_release + tick * period
            time.sleep(max(0, release - time.perf_counter()))
            start = time.perf_counter()
            q = robot.read().positions
            sampled = time.perf_counter()
            velocity = (q - previous) / (sampled - last_sample)
            last_sample, previous = sampled, q
            reading = imu.read()
            targets = policy.targets(reading.gyro, reading.gravity, names, q, velocity,
                                     [0.] * 3, [0.] * 4, [0.] * 6, 0.)
            robot.write(targets)
            end = time.perf_counter()
            costs.append(1000 * (end - start))
            misses += end > release + period
    finally:
        robot.close()
    print(f"fake hardware, 50 Hz, {ticks} ticks, {misses} missed deadlines")
    print(f"work ms: median={np.median(costs):.3f} p99={np.percentile(costs, 99):.3f} "
          f"max={max(costs):.3f}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model")
    parser.add_argument("--ticks", type=int, default=500)
    args = parser.parse_args()
    if args.ticks <= 0:
        parser.error("--ticks must be positive")
    measure(args.model, args.ticks)
