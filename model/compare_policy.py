"""Run a trained policy headless on a task and report walking + head behaviour.

usage (in microduck_rl):
  uv run python <share>/model/compare_policy.py <task_id> <checkpoint.pt> [num_envs] [seconds]

Same env/policy setup as mjlab's `play` (play=True config, actor-only load). No viewer, no training.
Reports per head joint: commanded delta from HOME vs actual delta, tracking error, joint speed.
"""
import math
import sys
from dataclasses import asdict

import torch

import mjlab_microduck.tasks  # noqa: F401  (registers tasks)
from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import MjlabOnPolicyRunner, RslRlVecEnvWrapper
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg, load_runner_cls

task, ckpt = sys.argv[1], sys.argv[2]
n = int(sys.argv[3]) if len(sys.argv) > 3 else 64
secs = float(sys.argv[4]) if len(sys.argv) > 4 else 20.0
HEAD = ["neck_pitch", "head_pitch", "head_yaw", "head_roll"]  # head_pose command order

torch.manual_seed(0)
env_cfg = load_env_cfg(task, play=True)
env_cfg.scene.num_envs = n
agent_cfg = load_rl_cfg(task)
base = ManagerBasedRlEnv(cfg=env_cfg, device="cuda:0")
env = RslRlVecEnvWrapper(base, clip_actions=agent_cfg.clip_actions)
runner = (load_runner_cls(task) or MjlabOnPolicyRunner)(env, asdict(agent_cfg), device="cuda:0")
runner.load(ckpt, load_cfg={"actor": True}, strict=True, map_location="cuda:0")
policy = runner.get_inference_policy(device="cuda:0")

robot = base.scene["robot"]
names = list(robot.joint_names)
hid = [names.index(j) for j in HEAD]
cm = base.command_manager
has_head_cmd = "head_pose" in cm.active_terms
print(f"task {task}  envs {n}  {secs:.0f} s  head_pose command: {has_head_cmd}")
if has_head_cmd:
    term = cm.get_term("head_pose")
    print(f"head_pose ranges (play): {getattr(term.cfg, 'ranges', '?')}")

obs = env.get_observations()
steps = int(secs / base.step_dt)
falls = 0
timeouts = 0
cmd_abs = torch.zeros(4, device="cuda:0")
act_abs = torch.zeros(4, device="cuda:0")
err_abs = torch.zeros(4, device="cuda:0")
spd = torch.zeros(4, device="cuda:0")
act_max = torch.zeros(4, device="cuda:0")
vx_cmd = vx_act = 0.0
with torch.inference_mode():
    for _ in range(steps):
        obs, _, dones, extras = env.step(policy(obs))
        to = extras.get("time_outs", torch.zeros_like(dones)).bool()
        falls += int((dones.bool() & ~to).sum())
        timeouts += int(to.sum())
        q = robot.data.joint_pos[:, hid] - robot.data.default_joint_pos[:, hid]
        qd = robot.data.joint_vel[:, hid]
        c = cm.get_command("head_pose")[:, :4] if has_head_cmd else torch.zeros_like(q)
        cmd_abs += c.abs().mean(0)
        act_abs += q.abs().mean(0)
        err_abs += (q - c).abs().mean(0)
        spd += qd.abs().mean(0)
        act_max = torch.maximum(act_max, q.abs().max(0).values)
        tw = cm.get_command("twist")
        vx_cmd += tw[:, 0].abs().mean().item()
        vx_act += robot.data.root_link_lin_vel_b[:, 0].abs().mean().item()

d = math.degrees
print(f"falls (terminations, not time-outs) in {secs:.0f} s x {n} envs: {falls}   time-outs: {timeouts}")
print(f"mean |vx| command {vx_cmd/steps:.3f} m/s   actual {vx_act/steps:.3f} m/s")
print(f"{'joint':12s} {'|cmd|':>8s} {'|actual|':>9s} {'|err|':>8s} {'max|act|':>9s} {'speed':>9s}")
for i, j in enumerate(HEAD):
    print(f"{j:12s} {d(cmd_abs[i]/steps):7.1f}° {d(act_abs[i]/steps):8.1f}° {d(err_abs[i]/steps):7.1f}° "
          f"{d(act_max[i]):8.1f}° {d(spd[i]/steps):6.1f}°/s")
