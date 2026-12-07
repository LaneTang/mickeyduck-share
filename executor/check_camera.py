"""Check the sim camera + perception against ground truth. No executor.

Places the duck at a few known poses, renders the head camera, detects tag ID 1, and compares the
estimated tag position (camera -> trunk via encoders + MJCF) with the true one.
usage (in microduck_rl): MUJOCO_GL=egl uv run --with opencv-python-headless python <share>/executor/check_camera.py <ckpt> <outdir>
"""
import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from perception import CameraKinematics, TagDetector, tag_in_trunk  # noqa: E402
from sim_backend import TAG_MARGIN, TAG_X, SimBackend  # noqa: E402

ckpt, out = sys.argv[1], Path(sys.argv[2])
out.mkdir(parents=True, exist_ok=True)
sim = SimBackend(ckpt, seed=0, tether=False)
det = TagDetector(sim.K, sim.D, sim.dictionary, sim.marker_size, 1)
kin = CameraKinematics()
tag_c = np.array([TAG_X, 0.0, TAG_MARGIN + sim.marker_size / 2])

for i, (x, y, yaw_deg, head_pitch) in enumerate([(0.0, 0.0, 0, 0.0), (-0.3, 0.2, -10, 0.0), (0.1, -0.1, 20, 0.0),
                                                 (0.25, 0.0, 0, 0.0), (0.25, 0.0, 0, 0.35), (0.25, 0.0, 0, -0.35)]):
    sim.reset(x, y, math.radians(yaw_deg), settle_s=1.0)
    sim.command(0, 0, 0, (0, head_pitch, 0, 0))
    for _ in range(40):
        sim.step()
    s = sim.read()
    tr = sim.truth()
    img = s.image if s.image is not None else sim._render()
    cv2.imwrite(str(out / f"cam_{i}.png"), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
    obs = det.detect(img, s.t)
    # truth: tag centre in the trunk frame
    cy, sy = math.cos(tr.yaw), math.sin(tr.yaw)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    q = sim.robot.data.root_link_quat_w[0].cpu().numpy()
    import mujoco
    Rw = np.zeros(9); mujoco.mju_quat2Mat(Rw, q.astype(np.float64)); Rw = Rw.reshape(3, 3)
    true_p = Rw.T @ (tag_c - tr.trunk_pos)
    cam_p, cam_R = sim.camera_pose_world()
    if obs is None:
        print(f"pose {i} ({x:+.2f},{y:+.2f},{yaw_deg:+d}°, head_pitch {head_pitch:+.2f}): NOT DETECTED   "
              f"true tag in trunk {np.round(true_p, 3)}  cam height {cam_p[2]:.3f}  cam fwd {np.round(-cam_R[:, 2], 2)}")
        continue
    R_tc, p_tc = kin.cam_in_trunk(s.joint_pos, s.joint_names)
    p, n = tag_in_trunk(obs, R_tc, p_tc)
    print(f"pose {i} ({x:+.2f},{y:+.2f},{yaw_deg:+d}°, head_pitch {head_pitch:+.2f}): est {np.round(p, 3)} true {np.round(true_p, 3)} "
          f"err {np.linalg.norm(p - true_p)*100:.1f} cm  normal {np.round(n, 2)}  reproj {obs.reproj_px:.2f}px  "
          f"cam fwd {np.round(-cam_R[:, 2], 2)}")
print("CHECK_CAMERA_DONE")
