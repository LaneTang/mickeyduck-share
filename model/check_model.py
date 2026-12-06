"""Check the MickeyDuck MJCF against Pollen's MicroDuck model (CPU MuJoCo).

Usage:
    .venv/bin/python check_model.py <path/to/upstream robot_walk.xml>

Checks: loads, joint names/order, masses, joint positions at zero, foot positions at
Pollen's STAND pose, and a 3 s hold-STAND drop test on a floor.
Writes mickeyduck/scene_walk.xml and check_report.json.
"""

import json
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
OURS = HERE / "mickeyduck" / "robot_walk.xml"

# Pollen HOME / STAND (microduck_constants.py), policy order
STAND = {
    "left_hip_yaw": 0.0, "left_hip_roll": -0.0873, "left_hip_pitch": -0.4579, "left_knee": -0.0049,
    "left_ankle": 0.4530, "neck_pitch": 0.3491, "head_pitch": 0.3491, "head_yaw": 0.0,
    "head_roll": 0.0, "mouth": 0.0, "right_hip_yaw": 0.0, "right_hip_roll": 0.0873,
    "right_hip_pitch": 0.4579, "right_knee": 0.0049, "right_ankle": -0.4530,
}
ORDER = list(STAND)

SCENE = """<mujoco model="scene">
  <include file="robot_walk.xml"/>
  <visual><headlight diffuse="0.6 0.6 0.6" ambient="0.3 0.3 0.3" specular="0 0 0"/>
    <global azimuth="160" elevation="-20"/></visual>
  <asset>
    <texture type="2d" name="groundplane" builtin="checker" mark="edge" rgb1="0.2 0.3 0.4"
      rgb2="0.1 0.2 0.3" markrgb="0.8 0.8 0.8" width="300" height="300"/>
    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="5 5" reflectance="0.2"/>
  </asset>
  <worldbody>
    <light pos="0 0 3.5" dir="0 0 -1" directional="true"/>
    <geom name="floor" size="0 0 0.05" type="plane" material="groundplane"/>
  </worldbody>
</mujoco>
"""


def load(path):
    m = mujoco.MjModel.from_xml_path(str(path))
    return m, mujoco.MjData(m)


def joint_names(m):
    return [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in range(m.njnt)]


def set_pose(m, d, pose, z=None):
    mujoco.mj_resetData(m, d)
    for n, v in pose.items():
        d.qpos[m.joint(n).qposadr[0]] = v
    if z is not None:
        d.qpos[2] = z
    mujoco.mj_forward(m, d)


def site(m, d, name):
    return d.site(name).xpos.copy()


def drop_test(m, d, seconds=3.0):
    set_pose(m, d, STAND)
    # put the lowest sole on the floor
    lowest = min(site(m, d, "left_foot")[2], site(m, d, "right_foot")[2])
    d.qpos[2] -= lowest - 0.001
    mujoco.mj_forward(m, d)
    d.ctrl[:] = [STAND[mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, a)] for a in range(m.nu)]
    z0 = d.qpos[2]
    for _ in range(int(seconds / m.opt.timestep)):
        mujoco.mj_step(m, d)
    up = d.xmat[m.body("trunk_base").id].reshape(3, 3)[:, 2]
    return {"trunk_z_start": round(float(z0), 4), "trunk_z_end": round(float(d.qpos[2]), 4),
            "tilt_deg": round(float(np.degrees(np.arccos(np.clip(up[2], -1, 1)))), 1),
            "fell": bool(up[2] < 0.7)}


def stand_torques(m, d, seconds=2.0):
    """Stiff position hold at STAND on the floor; joint torque needed (N m) after settling."""
    m.actuator_gainprm[:, 0] = 10; m.actuator_biasprm[:, 1] = -10; m.actuator_biasprm[:, 2] = -0.1
    m.actuator_forcerange[:] = [-20, 20]
    r = drop_test(m, d, seconds)
    tq = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, a): round(float(abs(d.actuator_force[a])), 3)
          for a in range(m.nu)}
    return r, tq


def main():
    upstream = Path(sys.argv[1]).resolve()
    (OURS.parent / "scene_walk.xml").write_text(SCENE)
    up_scene = upstream.parent / "scene_walk.xml"

    mo, do = load(OURS.parent / "scene_walk.xml")
    mu, du = load(up_scene)
    rep = {}

    names_o = [n for n in joint_names(mo) if n in STAND]
    acts_o = [mujoco.mj_id2name(mo, mujoco.mjtObj.mjOBJ_ACTUATOR, a) for a in range(mo.nu)]
    rep["joint_order_matches_pollen"] = names_o == ORDER and acts_o == ORDER
    rep["mass_kg"] = {"ours": round(float(mo.body_subtreemass[1]), 4),
                      "pollen": round(float(mu.body_subtreemass[1]), 4)}

    # joint anchors relative to trunk at zero pose (trunk frame == world at zero)
    set_pose(mo, do, {}); set_pose(mu, du, {})
    diffs = {}
    for n in ORDER:
        a = do.xanchor[mo.joint(n).id] - do.xpos[mo.body("trunk_base").id]
        b = du.xanchor[mu.joint(n).id] - du.xpos[mu.body("trunk_base").id]
        diffs[n] = {"ours_mm": (a * 1000).round(1).tolist(), "pollen_mm": (b * 1000).round(1).tolist()}
    rep["joint_anchor_at_zero"] = diffs

    # feet at STAND, relative to trunk
    for tag, m, d in (("ours", mo, do), ("pollen", mu, du)):
        set_pose(m, d, STAND)
        t = d.xpos[m.body("trunk_base").id]
        rep.setdefault("feet_at_stand_mm", {})[tag] = {
            s: ((site(m, d, s) - t) * 1000).round(1).tolist() for s in ("left_foot", "right_foot")}
        com = d.subtree_com[m.body("trunk_base").id]
        mid = (site(m, d, "left_foot") + site(m, d, "right_foot")) / 2
        rep.setdefault("com_minus_feet_mid_x_mm", {})[tag] = round(float((com[0] - mid[0]) * 1000), 1)

    rep["drop_test_hold_stand_3s"] = {"ours": drop_test(mo, do), "pollen": drop_test(mu, du)}
    # HD-1910 at 7.4 V: stall 1.47 N m (15 kg cm), rated 0.36 N m (3.7 kg cm)
    rep["stiff_stand"] = {}
    for tag, path in (("ours", OURS.parent / "scene_walk.xml"), ("pollen", up_scene)):
        m, d = load(path)
        r, tq = stand_torques(m, d)
        rep["stiff_stand"][tag] = {"result": r, "max_joint_torque_Nm": max(tq.values()), "torque_Nm": tq}
    (OURS.parent / "check_report.json").write_text(json.dumps(rep, indent=2))
    print(json.dumps(rep, indent=1))


if __name__ == "__main__":
    main()
