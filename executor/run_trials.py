"""Run desk-ArUco trials in sim and score them against TASK_DESK_ARUCO.md.

usage (in microduck_rl):
  MUJOCO_GL=egl uv run --with opencv-python-headless --with pyyaml python <share>/executor/run_trials.py \
      <checkpoint.pt> <outdir> [n_trials] [n_videos] [--no-tether] [--seed=N]
Writes <outdir>/results.csv, summary.txt, trial_XX.mp4 (third-person view + head-camera inset).
"""
import csv
import math
import sys
import time
from pathlib import Path

import cv2
import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from executor import Executor  # noqa: E402
from sim_backend import DESK_HALF, DT, TAG_X, SimBackend  # noqa: E402

args = [a for a in sys.argv[1:] if not a.startswith("--")]
ckpt, out = args[0], Path(args[1])
n_trials = int(args[2]) if len(args) > 2 else 10
n_videos = int(args[3]) if len(args) > 3 else 2
tether = "--no-tether" not in sys.argv
seed = int(next((a.split("=")[1] for a in sys.argv if a.startswith("--seed=")), "0"))
out.mkdir(parents=True, exist_ok=True)

sim = SimBackend(ckpt, seed=seed, tether=tether)
rng = np.random.default_rng(seed + 1)
third = mujoco.Renderer(sim.mjm, height=480, width=640)
vcam = mujoco.MjvCamera()
vcam.type = mujoco.mjtCamera.mjCAMERA_FREE
vcam.distance, vcam.elevation, vcam.azimuth = 1.6, -35.0, 160.0  # looking toward +x from behind the start area, sees the tag face


def frame(sen_img, state, t):
    vcam.lookat[:] = [0.5 * (sim.mjd.qpos[0] + TAG_X), 0.5 * sim.mjd.qpos[1], 0.1]
    third.update_scene(sim.mjd, camera=vcam)
    img = third.render().copy()
    if sen_img is not None:
        inset = cv2.resize(sen_img, (213, 160))
        img[8:168, 640 - 221:640 - 8] = inset
        cv2.rectangle(img, (640 - 222, 7), (640 - 7, 169), (255, 255, 255), 1)
    cv2.putText(img, f"t={t:5.1f}s  {state}", (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)


rows = []
for k in range(n_trials):
    x, y, yaw = rng.uniform(-0.55, 0.15), rng.uniform(-0.45, 0.45), rng.uniform(-math.pi, math.pi)
    sim.reset(x, y, yaw)
    ex = Executor(sim.K, sim.D, sim.dictionary, sim.marker_size, tag_id=1)
    vw = None
    if k < n_videos:
        vw = cv2.VideoWriter(str(out / f"trial_{k:02d}.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 25, (640, 480))
    reason, t_done, hold, last_img = "", None, 0.0, None
    trace = open(out / f"trace_{k:02d}.csv", "w")
    trace.write("t,state,vx,wz,head_pitch,imu_yaw,true_yaw,true_x,true_y,img,det_total,tag_seen_age\n")
    wall0 = time.time()
    while True:
        sen = sim.read()
        if sen.image is not None:
            last_img = sen.image
        (vx, vy, wz), head = ex.step(sen)
        sim.command(vx, vy, wz, head)
        sim.step()
        tr = sim.truth()
        if sim._k % 5 == 0:
            from executor import yaw_of
            trace.write(f"{tr.t:.2f},{ex.s.state},{vx:.3f},{wz:.3f},{head[1]:.2f},{math.degrees(yaw_of(sen.imu_quat)):.1f},"
                        f"{math.degrees(tr.yaw):.1f},{tr.trunk_pos[0]:.3f},{tr.trunk_pos[1]:.3f},{int(sen.image is not None)},"
                        f"{ex.s.detections},{tr.t - ex.s.tag_seen_t:.2f}\n")
        if vw is not None and sim._k % 2 == 0:
            vw.write(frame(last_img, ex.s.state, tr.t))
        if tr.fell:
            reason = "fell"; break
        if tr.touched_tag:
            reason = "touched_tag"; break
        if abs(tr.trunk_pos[0]) > DESK_HALF or abs(tr.trunk_pos[1]) > DESK_HALF:
            reason = "left_desk"; break
        if ex.s.state == "FAIL":
            reason = "executor_fail"; break
        if ex.s.state == "DONE":
            if t_done is None:
                t_done = tr.t
            hold = hold + DT if tr.speed < 0.03 else 0.0
            if hold >= 2.0:
                reason = "done"; break
        else:
            hold = 0.0  # left DONE (re-aligning): the 2 s hold starts over
        if tr.t > 60.0:
            reason = "timeout"; break
    trace.close()
    if vw is not None:
        vw.release()
    tr = sim.truth()
    gap = TAG_X - tr.mouth_tip[0]
    lat = tr.trunk_pos[1]
    head_err = math.degrees(abs((tr.yaw + math.pi) % (2 * math.pi) - math.pi))
    success = (reason == "done" and 0.15 <= gap <= 0.25 and abs(lat) <= 0.05 and head_err <= 15
               and not tr.touched_tag and tr.t <= 60)
    rows.append(dict(trial=k, start_x=round(x, 3), start_y=round(y, 3), start_yaw_deg=round(math.degrees(yaw)),
                     start_dist=round(math.hypot(TAG_X - x, y), 3), tether_N=round(sim._tether_f0, 2),
                     end=reason, success=success, time_s=round(tr.t, 1), gap_m=round(gap, 3), lat_m=round(lat, 3),
                     heading_err_deg=round(head_err, 1), detections=ex.s.detections, wall_s=round(time.time() - wall0)))
    print(rows[-1], flush=True)

with open(out / "results.csv", "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0]))
    w.writeheader(); w.writerows(rows)
ok = [r for r in rows if r["success"]]
ends = {}
for r in rows:
    ends[r["end"]] = ends.get(r["end"], 0) + 1
summ = (f"trials {len(rows)}  success {len(ok)} ({100*len(ok)/len(rows):.0f}%)  tether {tether}  seed {seed}\n"
        f"ends {ends}\n")
if ok:
    summ += (f"success: time {np.mean([r['time_s'] for r in ok]):.1f} s (max {max(r['time_s'] for r in ok)}), "
             f"gap {np.mean([r['gap_m'] for r in ok]):.3f} m, |lat| {np.mean([abs(r['lat_m']) for r in ok]):.3f} m, "
             f"heading {np.mean([r['heading_err_deg'] for r in ok]):.1f} deg\n")
(out / "summary.txt").write_text(summ)
print(summ)
