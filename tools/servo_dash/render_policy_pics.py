"""Render the policy HOME pose and each joint's + direction from the sim model (for the dashboard)."""
import sys, os, numpy as np, mujoco
from PIL import Image, ImageDraw
scene, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)
m = mujoco.MjModel.from_xml_path(scene); d = mujoco.MjData(m)
NAMES = "left_hip_yaw,left_hip_roll,left_hip_pitch,left_knee,left_ankle,neck_pitch,head_pitch,head_yaw,head_roll,right_hip_yaw,right_hip_roll,right_hip_pitch,right_knee,right_ankle".split(",")
HOME = [0.000,-0.087,-0.458,-0.005,0.453,0.349,0.349,0.000,0.000,0.000,0.087,0.458,0.005,-0.453]
adr = {n: m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in NAMES}
r = mujoco.Renderer(m, 420, 420)
def pose(over=None):
    d.qpos[:] = 0; d.qpos[2] = 0.13; d.qpos[3] = 1
    for n, h in zip(NAMES, HOME): d.qpos[adr[n]] = h
    if over: d.qpos[adr[over[0]]] += over[1]
    mujoco.mj_forward(m, d)
def shot(az, el=-10, dist=0.62):
    cam = mujoco.MjvCamera(); cam.lookat[:] = d.qpos[:3] + [0, 0, 0.03]; cam.distance = dist; cam.azimuth = az; cam.elevation = el
    r.update_scene(d, cam); return Image.fromarray(r.render())
def label(img, text):
    ImageDraw.Draw(img).text((8, 6), text, fill=(255, 255, 255)); return img
def strip(imgs):
    w = sum(i.width for i in imgs); s = Image.new("RGB", (w, imgs[0].height)); x = 0
    for i in imgs: s.paste(i, (x, 0)); x += i.width
    return s
# model forward axis: check which world axis the head/face points along
pose()
views = {"front": 0, "side (left)": 90, "back": 180, "3/4": 45}
# find the face: head body x position vs trunk
hb = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "bottom_head_shell"); tb = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "trunk_base")
print("head minus trunk (world):", np.round(d.xpos[hb] - d.xpos[tb], 3))
strip([label(shot(az), f"HOME {k}") for k, az in [("front", 180), ("left side", 270), ("3/4", 135)]]).save(f"{out}/home.jpg", quality=85)
lb = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "upper_leg_left")
left_y = d.xpos[lb][1] - d.xpos[tb][1]
side_az = {"left": 270 if left_y > 0 else 90, "right": 90 if left_y > 0 else 270}  # camera on that leg's side
print("left leg y offset", round(float(left_y), 3), side_az)
rgba0, mat0 = m.geom_rgba.copy(), m.geom_matid.copy()
def highlight(n):
    m.geom_rgba[:] = rgba0; m.geom_matid[:] = mat0
    jb = m.jnt_bodyid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)]
    for g in range(m.ngeom):
        b = m.geom_bodyid[g]
        while b not in (0, jb): b = m.body_parentid[b]
        if b == jb and m.geom_group[g] < 3:
            m.geom_matid[g] = -1; m.geom_rgba[g] = [0.85, 0.2, 0.15, 1]
for n in NAMES:
    if "yaw" in n or "roll" in n: az = 180  # front view
    elif n.startswith("left"): az = side_az["left"]
    elif n.startswith("right"): az = side_az["right"]
    else: az = side_az["left"]
    highlight(n)
    pose(); a = label(shot(az), f"{n}: HOME (red part moves)")
    pose((n, 0.35)); b = label(shot(az), f"{n}: HOME + 20 deg = positive")
    strip([a, b]).save(f"{out}/{n}.jpg", quality=85)
m.geom_rgba[:] = rgba0; m.geom_matid[:] = mat0
print("ok", sorted(os.listdir(out)))
