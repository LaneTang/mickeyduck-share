"""Check B: load a robot XML into Mjlab-Velocity-Flat-MicroDuck and step it. No training.

usage (in microduck_rl): uv run python <share>/model/check_in_task.py <robot_walk.xml> [num_envs] [seconds]
Zero action = hold the task's HOME pose (actions are offsets from it).
"""
import dataclasses
import math
import sys

import mujoco
import torch

import mjlab_microduck.tasks  # noqa: F401  (registers tasks)
from mjlab.envs import ManagerBasedRlEnv
from mjlab.tasks.registry import load_env_cfg

xml = sys.argv[1]
args = [a for a in sys.argv[1:] if not a.startswith("--")]
n = int(args[1]) if len(args) > 1 else 16
secs = float(args[2]) if len(args) > 2 else 4.0

cfg = load_env_cfg("Mjlab-Velocity-Flat-MicroDuck", play=True)
cfg.scene.num_envs = n
robot = cfg.scene.entities["robot"]

# Pollen body names, tree order (robot_walk.xml @ 29fe1f1). Tasks look some of these up by name.
POLLEN_BODIES = ["trunk_base", "yaw2roll", "hip_l", "upper_leg_left", "leg_left", "ankle_left",
                 "cable_guide", "neck_pitch", "yaw_bearing_surface", "bottom_head_shell", "jaw",
                 "yaw2roll_2", "hip_l_2", "upper_leg_right", "leg_right", "ankle_right"]


def spec_fn():
    spec = mujoco.MjSpec.from_file(xml)
    if "--rename-bodies" in sys.argv:
        bodies = [b for b in spec.bodies if b.name != "world"]
        assert len(bodies) == len(POLLEN_BODIES), [b.name for b in bodies]
        for b, new in zip(bodies, POLLEN_BODIES):
            print(f"  rename body {b.name} -> {new}")
            b.name = new
    return spec


cfg.scene.entities["robot"] = dataclasses.replace(robot, spec_fn=spec_fn)

env = ManagerBasedRlEnv(cfg=cfg, device="cuda:0")
obs, _ = env.reset()
r = env.scene["robot"]
m = env.sim.mj_model
print(f"xml: {xml}")
print(f"mass: {sum(m.body_mass):.3f} kg (whole scene)")
print(f"joints (policy order): {list(r.joint_names)}")
print(f"actuators: {len(r.actuator_names)}  action dim: {env.action_manager.total_action_dim}")
print({k: tuple(v.shape) for k, v in obs.items()})
print(f"step_dt: {env.step_dt} s")

steps = int(secs / env.step_dt)
act = torch.zeros(n, env.action_manager.total_action_dim, device=env.device)
z0 = r.data.root_link_pos_w[:, 2].clone()
dones = torch.zeros(n, dtype=torch.bool, device=env.device)
first_done = None
max_tilt = torch.zeros(n, device=env.device)
for i in range(steps):
    obs, rew, term, trunc, extras = env.step(act)
    g = r.data.projected_gravity_b
    tilt = torch.rad2deg(torch.acos((-g[:, 2]).clamp(-1, 1)))
    max_tilt = torch.maximum(max_tilt, torch.where(dones, max_tilt, tilt))
    if term.any() and first_done is None:
        first_done = i * env.step_dt
    dones |= term
    if not torch.isfinite(rew).all():
        print(f"NaN reward at step {i}")
        break
z = r.data.root_link_pos_w[:, 2]
print(f"held HOME (zero action) {secs:.1f} s, {n} envs")
print(f"  terminated (fell): {int(dones.sum())}/{n}  first at: {first_done}")
print(f"  trunk height start {z0.mean():.3f} m  end {z.mean():.3f} m")
print(f"  max tilt (before any fall): mean {max_tilt.mean():.1f} deg  max {max_tilt.max():.1f} deg")
print(f"  rewards finite: {bool(torch.isfinite(rew).all())}")
print("CHECK_B_DONE")
