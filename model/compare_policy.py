"""Run a trained policy headless on a task and report walking + head behaviour.

usage (in microduck_rl):
  uv run python <share>/model/compare_policy.py <task_id> <checkpoint.pt> [num_envs] [seconds] [--no-push] [--head=full|still]

--head=full (default): head_pose command range fixed at the final curriculum stage for the whole run.
--head=still: head_pose command fixed at 0 (look straight ahead), like a demo deploy.
Without this, the head range only updates on episode resets, so it depended on how many envs fell
(found 2026-12-06): runs with different fall counts got different head commands.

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

args = [a for a in sys.argv[1:] if not a.startswith("--")]
task, ckpt = args[0], args[1]
n = int(args[2]) if len(args) > 2 else 64
secs = float(args[3]) if len(args) > 3 else 20.0
no_push = "--no-push" in sys.argv
HEAD = ["neck_pitch", "head_pitch", "head_yaw", "head_roll"]  # head_pose command order

torch.manual_seed(0)
env_cfg = load_env_cfg(task, play=True)
env_cfg.scene.num_envs = n
if no_push:
    env_cfg.events.pop("push_robot", None)
head_mode = next((a.split("=", 1)[1] for a in sys.argv if a.startswith("--head=")), "full")
head_stages = env_cfg.curriculum.pop("head_pose_range").params["range_stages"]
env_cfg.commands["head_pose"].ranges = (
    tuple(head_stages[-1]["ranges"]) if head_mode == "full" else tuple((0.0, 0.0) for _ in range(4)))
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
print(f"task {task}  envs {n}  {secs:.0f} s  pushes: {not no_push}  head: {head_mode}  ckpt: {ckpt.split('/')[-1]}")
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
e_xy = e_yaw = a_rate = 0.0
tau_mean = torch.zeros(len(names), device="cuda:0")
tau_max = torch.zeros(len(names), device="cuda:0")
prev_a = None
with torch.inference_mode():
    for _ in range(steps):
        a = policy(obs)
        if prev_a is not None:
            a_rate += (a - prev_a).abs().mean().item()
        prev_a = a.clone()
        obs, _, dones, extras = env.step(a)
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
        e_xy += (tw[:, :2] - robot.data.root_link_lin_vel_b[:, :2]).norm(dim=1).mean().item()
        e_yaw += (tw[:, 2] - robot.data.root_link_ang_vel_b[:, 2]).abs().mean().item()
        tau = robot.data.actuator_force.abs()
        tau_mean += tau.mean(0)
        tau_max = torch.maximum(tau_max, tau.max(0).values)

d = math.degrees
print(f"falls (terminations, not time-outs) in {secs:.0f} s x {n} envs: {falls}   time-outs: {timeouts}")
print(f"mean |vx| command {vx_cmd/steps:.3f} m/s   actual {vx_act/steps:.3f} m/s")
print(f"velocity tracking error: xy {e_xy/steps:.3f} m/s   yaw {e_yaw/steps:.3f} rad/s")
print(f"action rate (mean |a_t - a_t-1|): {a_rate/(steps-1):.4f}")
print(f"torque |mean| / max per joint (N m; HD-1910 rated 0.36, stall 1.47):")
for i, j in enumerate(names):
    print(f"  {j:16s} {tau_mean[i]/steps:.3f} / {tau_max[i]:.3f}")
print(f"{'joint':12s} {'|cmd|':>8s} {'|actual|':>9s} {'|err|':>8s} {'max|act|':>9s} {'speed':>9s}")
for i, j in enumerate(HEAD):
    print(f"{j:12s} {d(cmd_abs[i]/steps):7.1f}° {d(act_abs[i]/steps):8.1f}° {d(err_abs[i]/steps):7.1f}° "
          f"{d(act_max[i]):8.1f}° {d(spd[i]/steps):6.1f}°/s")
