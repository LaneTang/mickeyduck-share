"""Deterministic layouts with disjoint practice and held-out seed ranges."""
import math
import random


def sample_layout(seed, split):
    if type(seed) is not int or split not in ("practice", "test"):
        raise ValueError("invalid layout seed or split")
    if (split == "practice" and not 0 <= seed <= 999) or (split == "test" and seed < 10000):
        raise ValueError("practice seeds must be 0..999; test seeds must be >=10000")
    rng = random.Random(seed)
    return dict(seed=seed, split=split,
                robot_pose=[rng.uniform(-.55, .15), rng.uniform(-.45, .45), rng.uniform(-math.pi, math.pi)],
                tag_pose=[rng.uniform(.35, .65), rng.uniform(-.25, .25),
                          rng.uniform(-math.pi/6, math.pi/6)])
