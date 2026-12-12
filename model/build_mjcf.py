"""Build the MickeyDuck MJCF (v0) from our CAD URDF export.

Usage:
    .venv/bin/python build_mjcf.py <path/to/mickeyduck_description> [<path/to/upstream robot_walk.xml>]
        [--payload=offboard|onboard|tethered]   (default offboard)

Writes model/mickeyduck/{robot_walk.xml, scene_walk.xml, assets/}.

v0 = CAD only. Names, joint order and sign follow Pollen's microduck_rl so the
training code can load it. Masses, motor model, IMU spot and calibration are
placeholders until the robot is built. See model/README.md.
"""

import json
import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
OUT = HERE / "mickeyduck"

# our URDF joint -> Pollen joint name (policy order below)
RENAME = {
    "L_yaw": "left_hip_yaw", "L_roll": "left_hip_roll", "L_pitch": "left_hip_pitch",
    "L_knee": "left_knee", "L_ankle": "left_ankle",
    "neck_base": "neck_pitch", "neck_pitch": "head_pitch",
    "head_yaw": "head_yaw", "head_roll": "head_roll", "jaw": "mouth",
    "R_yaw": "right_hip_yaw", "R_roll": "right_hip_roll", "R_pitch": "right_hip_pitch",
    "R_knee": "right_knee", "R_ankle": "right_ankle",
}
# our URDF link -> Pollen body name (the training tasks select bodies by these names)
BODY_NAME = {
    "base_link": "trunk_base",
    "L_yaw_link": "yaw2roll", "L_roll_link": "hip_l", "L_pitch_link": "upper_leg_left",
    "L_knee_link": "leg_left", "L_ankle_link": "ankle_left",
    "R_yaw_link": "yaw2roll_2", "R_roll_link": "hip_l_2", "R_pitch_link": "upper_leg_right",
    "R_knee_link": "leg_right", "R_ankle_link": "ankle_right",
    "neck_base_link": "cable_guide", "neck_pitch_link": "neck_pitch",
    "head_yaw_link": "yaw_bearing_surface", "head_roll_link": "bottom_head_shell", "jaw_link": "jaw",
}
POLICY_ORDER = [
    "left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
    "neck_pitch", "head_pitch", "head_yaw", "head_roll", "mouth",
    "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle",
]
# CAD parts (from evidence/export-manifest.json)
SOLE_PART = {"L_ankle_link": 27, "R_ankle_link": 68}
IMU_PCB_PART = 11      # 3D_imu_to_dxl PCB, placeholder for the real IMU spot
CAMERA_PART = 45       # lens


def f(v):
    return " ".join(f"{x:.9g}" for x in v)


# ---- Payload. Edit here when real weights / spots are known. Masses kg, positions m (link frame).
SERVO_KG = 0.021          # HD-1910-C001 datasheet: 21 ± 2 g (CAD export used 20 g)
PLASTIC_DENSITY = 350     # kg/m^3 effective, used by the CAD export (hull volume x density)
# original CAD electronics we don't carry (CAD part index: why)
REMOVE_PARTS = {
    0: "NP-F970 battery (original design)",
    11: "old IMU-to-DXL PCB", 12: "old wire hub PCB", 13: "old pogo-pin PCB",
    45: "old lens (replaced by USB camera)",
    47: "Pi robot HAT", 48: "Pi Zero 2W",
}
# Trunk shell (base_link) spans x -50..31, y -32..32, z -27..59 mm.
# Each part: name, link, where, kg, box size (m) or None.
#   where = ("part", CAD index, offset) -> CAD part centre + offset;  ("at", xyz) -> fixed spot;
#   ("head_centre", offset) -> centre of the head shell + offset.
LIPO = 0.120   # 2S 2200 mAh XT60, typical 110-130 g. Box ~105 x 34 x 18 mm.
PAYLOADS = {
    # User's design, Dec 6: batteries hang around the body, Pi 5 in the head, camera + ToF
    # on the face, IMU in the body, servo boards on the duck (spot TBD). Only the Pi 5
    # power cable goes off the duck.
    "onboard": [
        ("LiPo R, right side", "base_link", ("at", (-0.010, -0.041, 0.016)), LIPO, (0.105, 0.018, 0.034)),
        ("LiPo L, left side", "base_link", ("at", (-0.010, 0.041, 0.016)), LIPO, (0.105, 0.018, 0.034)),
        ("LiPo U, back", "base_link", ("at", (-0.059, 0.0, 0.016)), LIPO, (0.018, 0.105, 0.034)),
        ("3 Waveshare servo boards (spot TBD: in trunk)", "base_link", ("part", 4, (0, 0, 0.010)), 0.030, (0.045, 0.030, 0.020)),
        ("BNO055 breakout (body)", "base_link", ("part", 11, (0, 0, 0)), 0.003, None),
        ("cables in body (USB x3, battery leads, servo bus)", "base_link", ("part", 4, (0, 0, 0)), 0.050, None),
        ("Raspberry Pi 5 + active cooler (head)", "head_roll_link", ("head_centre", (0, 0, 0)), 0.065, (0.085, 0.056, 0.022)),
        ("cables in head/neck", "head_roll_link", ("head_centre", (0, 0, -0.015)), 0.010, None),
        ("USB camera (face)", "head_roll_link", ("part", 45, (0, 0, 0)), 0.010, None),
        ("ToF module (face)", "head_roll_link", ("part", 45, (0, 0, -0.010)), 0.003, None),
    ],
    # Dec 10 owner update: Pi 5 and LiPos come OFF the duck (on the bench, cables to the duck).
    # Power support (CAD part 1) carries 2 Waveshare boards + BNO055; 3rd board at the bottom back of the head.
    "offboard": [
        ("2 Waveshare boards on power support", "base_link", ("part", 1, (0, 0, 0.012)), 0.020, (0.042, 0.033, 0.016)),
        ("BNO055 on power support wall", "base_link", ("part", 1, (0, 0, 0.015)), 0.003, None),
        ("cables in body (servo bus, USB/I2C tether)", "base_link", ("part", 1, (0, 0, 0)), 0.030, None),
        ("3rd Waveshare board, bottom back of head (spot TBD)", "head_roll_link", ("head_centre", (-0.025, 0, -0.015)), 0.010, (0.042, 0.033, 0.016)),
        ("cables in head/neck", "head_roll_link", ("head_centre", (0, 0, -0.015)), 0.005, None),
        ("USB camera (face)", "head_roll_link", ("part", 45, (0, 0, 0)), 0.010, None),
        ("ToF module (face)", "head_roll_link", ("part", 45, (0, 0, -0.010)), 0.003, None),
    ],
    # HARDWARE.md Nov 28 bench setup: Pi, PSU, boards, LiPos on a rack next to the duck.
    "tethered": [
        ("BNO055 breakout", "base_link", ("part", 11, (0, 0, 0)), 0.003, None),
        ("on-robot cables (servo bus, I2C, USB)", "base_link", ("part", 4, (0, 0, 0)), 0.020, None),
        ("USB camera", "head_roll_link", ("part", 45, (0, 0, 0)), 0.010, None),
        ("ToF module", "head_roll_link", ("part", 45, (0, 0, -0.010)), 0.003, None),
    ],
}
PAYLOAD = "offboard"


def box_I(m, size):
    a, b, c = size
    return m / 12 * np.diag([b * b + c * c, a * a + c * c, a * a + b * b])


def read_hull(path):
    """Volume (m^3) and centroid (m, link frame) of a closed STL hull."""
    from struct import unpack
    raw = Path(path).read_bytes()
    n = unpack("<I", raw[80:84])[0]
    t = np.frombuffer(raw[84:84 + n * 50], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))["v"]
    t = t.reshape(-1, 3, 3).astype(float)
    v6 = np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2]))
    return v6.sum() / 6, (t.sum(1) * v6[:, None]).sum(0) / (4 * v6.sum())


def point_I(m, r):
    """Inertia of a point mass m at r, about the origin."""
    r = np.asarray(r, float)
    return m * (r @ r * np.eye(3) - np.outer(r, r))


def adjust_inertial(M, c, Ic, changes):
    """Add (+m) / remove (-m) point masses. Returns new mass, COM, inertia about COM."""
    Io = Ic + point_I(M, c)
    mc = M * np.asarray(c, float)
    for ch in changes:
        m, r = ch[0], ch[1]
        own = ch[2] if len(ch) > 2 else np.zeros((3, 3))
        M += m
        mc = mc + m * np.asarray(r, float)
        Io = Io + np.sign(m) * point_I(abs(m), r) + own
    c2 = mc / M
    I2 = Io - point_I(M, c2)
    ev = np.linalg.eigvalsh(I2)
    assert ev.min() > 0 and ev.sum() >= 2 * ev.max() - 1e-12, f"bad inertia {ev}"
    return M, c2, I2


def upstream_axes(upstream_xml):
    """World joint axes of Pollen's model at qpos0, by joint name."""
    import mujoco
    m = mujoco.MjModel.from_xml_path(str(upstream_xml))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    out = {}
    for j in range(m.njnt):
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j)
        if name in POLICY_ORDER:
            out[name] = (d.xaxis[j].copy(), tuple(m.jnt_range[j]))
    return out


def main():
    global PAYLOAD
    args = [a for a in sys.argv[1:] if not a.startswith("--payload=")]
    for a in sys.argv[1:]:
        if a.startswith("--payload="):
            PAYLOAD = a.split("=", 1)[1]
    src = Path(args[0]).resolve()
    upstream_xml = Path(args[1]).resolve() if len(args) > 1 else None
    urdf = ET.parse(src / "urdf" / "mickeyduck.urdf").getroot()
    manifest = json.loads((src / "evidence" / "export-manifest.json").read_text())

    links = {l.get("name"): l for l in urdf.findall("link")}
    joints = urdf.findall("joint")
    children = {}
    for j in joints:
        children.setdefault(j.find("parent").get("link"), []).append(j)
    # tree order = qpos order: left leg, neck/head/mouth, right leg (same as Pollen)
    rank = {"L_yaw": 0, "neck_base": 1, "R_yaw": 2}
    children["base_link"].sort(key=lambda j: rank[j.get("name")])

    ref = upstream_axes(upstream_xml) if upstream_xml else {}
    report = {"joints": {}}

    # world position of each link frame at zero (all frames parallel to world)
    link_pos = {"base_link": np.zeros(3)}
    for j in joints:  # URDF lists parents before children here
        p = link_pos[j.find("parent").get("link")]
        link_pos[j.find("child").get("link")] = p + np.array(
            [float(x) for x in j.find("origin").get("xyz").split()])

    # assets
    (OUT / "assets").mkdir(parents=True, exist_ok=True)
    mesh_names = []
    for l in links.values():
        for c in l.findall("collision"):
            fn = Path(c.find("geometry/mesh").get("filename")).name
            shutil.copy(src / "meshes" / "collision" / fn, OUT / "assets" / fn)
            mesh_names.append(Path(fn).stem)

    # per-part mass as the CAD export estimated it, and centre in its link frame
    parts = []
    for i, p in enumerate(manifest["parts"]):
        vol, cen = read_hull(src / "meshes" / "collision" / f"part_{i:03d}.stl")
        servo = p["category"] == "舵机"
        parts.append({"link": p["link"], "name": p["source_part"], "servo": servo, "centre": cen,
                      "cad_kg": 0.020 if servo else max(vol * PLASTIC_DENSITY, 0.001)})
    changes = {}  # link -> [(+/- kg, centre)]
    mass_log = {"payload": PAYLOAD, "removed": [], "added": [], "servo_kg": SERVO_KG}
    for i, p in enumerate(parts):
        if p["servo"]:
            changes.setdefault(p["link"], []).append((SERVO_KG - p["cad_kg"], p["centre"]))
    for i, why in REMOVE_PARTS.items():
        p = parts[i]
        changes.setdefault(p["link"], []).append((-p["cad_kg"], p["centre"]))
        mass_log["removed"].append({"part": i, "what": why, "cad_g": round(p["cad_kg"] * 1000, 1)})
    head_lo = np.array(manifest["bounds_m"][2 * list(links).index("head_roll_link")])
    head_hi = np.array(manifest["bounds_m"][2 * list(links).index("head_roll_link") + 1])
    head_centre = (head_lo + head_hi) / 2 - link_pos["head_roll_link"]
    boxes = {}  # link -> [(name, pos, size)] for visuals
    for name, link, where, kg, size in PAYLOADS[PAYLOAD]:
        if where[0] == "part":
            r = parts[where[1]]["centre"] + np.array(where[2])
        elif where[0] == "head_centre":
            r = head_centre + np.array(where[1])
        else:
            r = np.array(where[1], float)
        own = box_I(kg, size) if size else np.zeros((3, 3))
        changes.setdefault(link, []).append((kg, r, own))
        if size:
            boxes.setdefault(link, []).append((name, r, size))
        mass_log["added"].append({"what": name, "link": link, "g": round(kg * 1000, 1), "pos_mm": (r * 1000).round(1).tolist()})
    sites = {"imu": parts[IMU_PCB_PART]["centre"], "camera": parts[CAMERA_PART]["centre"]}

    def body_xml(link_name, joint, indent):
        pad = "  " * indent
        l = links[link_name]
        lines = []
        if joint is None:
            z0 = manifest["base_height_for_ground_m"] + 0.005
            lines.append(f'{pad}<body name="trunk_base" pos="0 0 {z0:.4f}" childclass="microduck">')
            lines.append(f'{pad}  <freejoint name="trunk_base_freejoint"/>')
        else:
            pos = [float(x) for x in joint.find("origin").get("xyz").split()]
            axis = np.array([float(x) for x in joint.find("axis").get("xyz").split()])
            name = RENAME[joint.get("name")]
            lo, hi = (float(joint.find("limit").get(k)) for k in ("lower", "upper"))
            flipped = False
            if name in ref:
                up_axis, (ulo, uhi) = ref[name]
                dot = float(np.dot(axis / np.linalg.norm(axis), up_axis))
                if dot < 0:
                    axis, flipped = -axis, True
                lo, hi = ulo, uhi  # Pollen's ranges; ours were viewer placeholders
                report["joints"][name] = {"urdf": joint.get("name"), "axis_dot_pollen": round(abs(dot), 4),
                                          "flipped": flipped}
            lines.append(f'{pad}<body name="{BODY_NAME[link_name]}" pos="{f(pos)}">')
            lines.append(f'{pad}  <joint name="{name}" axis="{f(axis)}" range="{lo:.6f} {hi:.6f}" class="chosen_actuator"/>')
        inert = l.find("inertial")
        I = inert.find("inertia")
        g = {k: float(I.get(k)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")}
        Ic = np.array([[g["ixx"], g["ixy"], g["ixz"]], [g["ixy"], g["iyy"], g["iyz"]], [g["ixz"], g["iyz"], g["izz"]]])
        M0 = float(inert.find("mass").get("value"))
        c0 = np.array([float(x) for x in inert.find("origin").get("xyz").split()])
        M, c, Ic = adjust_inertial(M0, c0, Ic, changes.get(link_name, []))
        report.setdefault("link_mass_g", {})[link_name] = {"cad": round(M0 * 1000, 1), "now": round(M * 1000, 1)}
        fi = [Ic[0, 0], Ic[1, 1], Ic[2, 2], Ic[0, 1], Ic[0, 2], Ic[1, 2]]
        lines.append(f'{pad}  <inertial pos="{f(c)}" mass="{M:.9g}" fullinertia="{f(fi)}"/>')
        for c in l.findall("collision"):
            stem = Path(c.find("geometry/mesh").get("filename")).stem
            idx = int(stem.split("_")[1])
            if idx in REMOVE_PARTS:
                continue  # not on our robot
            lines.append(f'{pad}  <geom class="visual" mesh="{stem}"/>')
            if SOLE_PART.get(link_name) == idx:
                side = "left" if link_name.startswith("L") else "right"
                lines.append(f'{pad}  <geom name="{side}_foot_collision" class="collision" mesh="{stem}"/>')
        for bname, bpos, bsize in boxes.get(link_name, []):
            lines.append(f'{pad}  <!-- {bname} -->')
            lines.append(f'{pad}  <geom type="box" class="visual" size="{f(np.array(bsize) / 2)}" pos="{f(bpos)}" rgba="0.85 0.35 0.2 1"/>')
        # sites
        if link_name == "base_link":
            lines.append(f'{pad}  <!-- TODO: real BNO055 spot and direction. Placeholder = old IMU PCB centre. -->')
            lines.append(f'{pad}  <site name="imu" group="3" pos="{f(sites["imu"])}"/>')
        if link_name in SOLE_PART:
            side = "left" if link_name.startswith("L") else "right"
            # sole bottom centre, from the sole hull vertices (world frame = link frame at zero)
            from struct import unpack
            raw = (OUT / "assets" / f"part_{SOLE_PART[link_name]:03d}.stl").read_bytes()
            n = unpack("<I", raw[80:84])[0]
            v = np.frombuffer(raw[84:84 + n * 50], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))["v"].reshape(-1, 3)
            sole_world = np.array([(v[:, 0].min() + v[:, 0].max()) / 2, (v[:, 1].min() + v[:, 1].max()) / 2, v[:, 2].min()])
            lines.append(f'{pad}  <site name="{side}_foot" group="3" pos="{f(sole_world)}"/>')
            report[f"{side}_sole_bottom_link_frame"] = sole_world.round(4).tolist()
        if link_name == "head_roll_link":
            cam = sites["camera"]
            lines.append(f'{pad}  <!-- TODO: camera/ToF placement from the new face plate. -->')
            lines.append(f'{pad}  <site name="head_camera" group="3" pos="{f(cam)}"/>')
            lines.append(f'{pad}  <site name="tof" group="3" pos="{f(cam)}"/>')
            lines.append(f'{pad}  <site name="imu_head" group="3" pos="{f(cam)}"/>')
        if link_name == "jaw_link":
            lines.append(f'{pad}  <site name="mouth_tip" group="3" pos="0.03 0 0"/>')
        for cj in children.get(link_name, []):
            lines += body_xml(cj.find("child").get("link"), cj, indent + 1)
        lines.append(f"{pad}</body>")
        return lines

    body = "\n".join(body_xml("base_link", None, 2))
    jp = (HERE / "upstream" / "joints_properties.xml").read_text()
    meshes = "\n".join(f'    <mesh name="{n}" file="{n}.stl"/>' for n in mesh_names)
    acts = "\n".join(f'    <position class="chosen_actuator" name="{n}" joint="{n}"/>' for n in POLICY_ORDER)
    sensors = (HERE / "upstream" / "sensors.xml").read_text()

    robot = f"""<?xml version="1.0"?>
<!-- GENERATED by model/build_mjcf.py from the MickeyDuck FT v2.2 CAD URDF. Do not edit by hand.
     v0, CAD only: masses are estimates, actuator class is Pollen's XL330 placeholder
     (the training code swaps in its own actuator model), IMU spot is a placeholder. -->
<mujoco model="mickeyduck">
  <compiler angle="radian" meshdir="assets" autolimits="true"/>
  <default>
    <default class="microduck">
      <joint frictionloss="0.1" armature="0.005"/>
      <position kp="50" dampratio="1"/>
      <default class="visual">
        <geom type="mesh" contype="0" conaffinity="0" group="2" rgba="0.72 0.77 0.83 1"/>
      </default>
      <default class="collision">
        <geom type="mesh" group="3"/>
      </default>
    </default>
  </default>
  <!-- Pollen joints_properties.xml -->
{jp}
  <worldbody>
{body}
  </worldbody>
  <asset>
{meshes}
  </asset>
  <actuator>
{acts}
  </actuator>
{sensors}
</mujoco>
"""
    (OUT / "robot_walk.xml").write_text(robot)
    report["mass_changes"] = mass_log
    report["total_mass_g"] = {k: round(sum(v[k] for v in report["link_mass_g"].values()), 1) for k in ("cad", "now")}
    (OUT / "build_report.json").write_text(json.dumps(report, indent=2))
    print(json.dumps({k: report[k] for k in ("total_mass_g", "mass_changes")}, indent=1))


if __name__ == "__main__":
    main()
