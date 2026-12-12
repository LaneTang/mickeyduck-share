"""Deterministic layouts with disjoint practice and held-out seed ranges."""
import math
import random


def sample_layout(seed, split):
    if type(seed) is not int or split not in ("practice", "test"):
        raise ValueError("invalid layout seed or split")
    if (split == "practice" and not 0 <= seed <= 999) or (split == "test" and seed < 10000):
        raise ValueError("practice seeds must be 0..999; test seeds must be >=10000")
    rng = random.Random(seed)
    while True:  # resample until the duck starts in front of the tag face (about 5% of draws do not)
        robot = [rng.uniform(-.55, .15), rng.uniform(-.45, .45), rng.uniform(-math.pi, math.pi)]
        tag = [rng.uniform(.35, .65), rng.uniform(-.25, .25), rng.uniform(-math.pi/6, math.pi/6)]
        if front_distance(robot, tag) >= MIN_START_IN_FRONT_M:
            return dict(seed=seed, split=split, robot_pose=robot, tag_pose=tag)


MIN_START_IN_FRONT_M = .30


def front_distance(robot_pose, tag_pose):
    """Distance of the robot start in front of the tag plane, along the tag normal (negative = behind)."""
    c, s = math.cos(tag_pose[2]), math.sin(tag_pose[2])
    return c*(tag_pose[0]-robot_pose[0]) + s*(tag_pose[1]-robot_pose[1])
