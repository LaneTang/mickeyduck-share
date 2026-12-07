"""Fixed velocity commands (vx, vy, wz) for 5 s each, no pushes, head still: how much of each command the duck follows.
usage (in microduck_rl): uv run python <share>/model/probe_turn.py <task_id> <checkpoint.pt>
"""
import sys, math, torch
from dataclasses import asdict
import mjlab_microduck.tasks  # noqa
from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import MjlabOnPolicyRunner, RslRlVecEnvWrapper
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg, load_runner_cls
task, ckpt = sys.argv[1], sys.argv[2]
cases = [(0.0, 0.0, 0.5), (0.0, 0.0, 1.0), (0.2, 0.0, 0.5), (-0.3, 0.0, 0.0), (0.0, 0.25, 0.0)]
c = load_env_cfg(task, play=True); c.scene.num_envs = 64
c.events.pop("push_robot", None)
c.curriculum.pop("head_pose_range", None); c.commands["head_pose"].ranges = tuple((0.0, 0.0) for _ in range(4))
c.curriculum.pop("standing_envs", None)
tw = c.commands["twist"]; tw.rel_standing_envs = 0.0; tw.rel_turn_in_place_envs = 0.0; tw.resampling_time_range = (1e6, 1e6)
a = load_rl_cfg(task); b = ManagerBasedRlEnv(cfg=c, device="cuda:0"); e = RslRlVecEnvWrapper(b, clip_actions=a.clip_actions)
r = (load_runner_cls(task) or MjlabOnPolicyRunner)(e, asdict(a), device="cuda:0"); r.load(ckpt, load_cfg={"actor": True}, strict=True, map_location="cuda:0")
o = None; p = r.get_inference_policy(device="cuda:0"); rob = b.scene["robot"]; term = b.command_manager.get_term("twist")
o = e.get_observations()
for vx, vy, wz in cases:
    pass
    cmd = term.vel_command_b
    acc = torch.zeros(3, device="cuda:0"); falls = 0; n = 0
    with torch.inference_mode():
        for i in range(250):  # 5 s
            cmd[:] = torch.tensor([vx, vy, wz], device="cuda:0")
            o, _, d, ex = e.step(p(o))
            to = ex.get("time_outs", torch.zeros_like(d)).bool(); falls += int((d.bool() & ~to).sum())
            if i >= 50:  # skip first 1 s
                acc += torch.stack([rob.data.root_link_lin_vel_b[:, 0].mean(), rob.data.root_link_lin_vel_b[:, 1].mean(), rob.data.root_link_ang_vel_b[:, 2].mean()]); n += 1
    m = (acc / n).tolist()
    print(f"cmd vx {vx:+.2f} vy {vy:+.2f} wz {wz:+.2f}  ->  actual vx {m[0]:+.3f} vy {m[1]:+.3f} wz {m[2]:+.3f}  ({100*m[2]/wz if wz else float('nan'):.0f}% of turn)  falls {falls}")
