"""Deterministic standing motions. Unselected joints keep the policy's stand target."""

import numpy as np
from ...policy_runtime import JOINTS
from . import home, joint, look, nod

KEYS = {"home": set(), "look": {"yaw", "pitch"}, "joint": {"name", "angle"},
        "nod": {"times"}, "relax": set()}


class DirectMotion:
    def __init__(self, name, args, position, lower, upper):
        self.name = name
        self.initial = np.array(position)
        self.final = self.initial.copy()
        if name == "nod":
            targets = {"head_pitch": position[JOINTS.index("head_pitch")]}
        else:
            targets = {"home": home.targets, "look": look.targets, "joint": joint.targets}[name](args)
        self.indices = [JOINTS.index(j) for j in targets]
        self.final[self.indices] = list(targets.values())
        for i in self.indices:
            if not lower[i] <= self.final[i] <= upper[i]:
                raise ValueError(f"{JOINTS[i]}={self.final[i]:.3f}, allowed [{lower[i]:.3f}, {upper[i]:.3f}] rad")
        if name == "nod":
            i = self.indices[0]
            self.amplitude = nod.amplitude(position[i], lower[i], upper[i])
            self.duration = args["times"] * 0.8
        else:
            self.duration = max(0.3, float(np.max(np.abs(self.final-self.initial))) / 0.60)

    def target(self, stand, elapsed):
        out = stand.copy()
        idx = self.indices
        if self.name == "nod":
            out[idx] = self.initial[idx] + nod.offset(self.amplitude, min(elapsed, self.duration))
        else:
            u = min(1., max(0., elapsed/self.duration))
            smooth = u*u*(3-2*u)
            out[idx] = self.initial[idx] + smooth*(self.final[idx]-self.initial[idx])
        return out

    def settled(self, position, velocity):
        idx = self.indices
        return np.max(np.abs(position[idx]-self.final[idx])) < 0.035 and np.max(np.abs(velocity[idx])) < 0.15
