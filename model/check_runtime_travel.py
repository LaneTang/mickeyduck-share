"""Replay mouth-v1 walks and yaw-controlled turns against measured joint travel on CPU.

Run in microduck_rl using its virtualenv. Put the Pi duck_core package and
the ROS duck_executor package on PYTHONPATH. Arguments are the policy ONNX,
scene_walk.xml and the duck_bringup config directory. Each seed resamples
only the 3–6 physics-step actuator delay. Stop at the first tilt above 45°.
"""
import argparse
import hashlib
import math
from pathlib import Path

import mujoco as mj
import numpy as np
import onnxruntime as ort
import yaml
from duck_core.safety import SafetyFilter, SafetyLimits
from bam.model import load_model
from bam.mujoco import MujocoController
from duck_executor.policy_runtime import HOME, JOINTS, check_metadata, observation
from duck_executor.primitives.policy import stand, turn

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("weights", type=Path)
parser.add_argument("scene", type=Path)
parser.add_argument("config_dir", type=Path)
motion = parser.add_mutually_exclusive_group()
motion.add_argument("--speeds", type=float, nargs="+", help="forward walk commands in m/s")
motion.add_argument("--turn-deg", type=float, nargs="+", help="closed-loop turn angles in degrees")
modes = ["unfiltered", "deployed", "travel_only", "rate_only"]
parser.add_argument("--filters", choices=modes, nargs="+", default=modes)
parser.add_argument("--seeds", type=int, default=5)
parser.add_argument("--settle-seconds", type=float, default=1.2,
                    help="observation time starting at motion expiry, including the 0.20 s ramp")
args = parser.parse_args()
if not np.isfinite(args.settle_seconds) or args.settle_seconds < .4:
    parser.error("--settle-seconds must cover at least the 0.20 s ramp and 0.20 s IMU dwell")
weights, scene, config_dir = args.weights, args.scene, args.config_dir
print("ONNX SHA256", hashlib.sha256(weights.read_bytes()).hexdigest())
session_options = ort.SessionOptions()
session_options.intra_op_num_threads = session_options.inter_op_num_threads = 1
policy = ort.InferenceSession(str(weights), session_options, providers=["CPUExecutionProvider"])
check_metadata(policy.get_modelmeta().custom_metadata_map)
axes = yaml.safe_load((config_dir / "joints.yaml").read_text())["joints"]
limits = yaml.safe_load((config_dir / "limits.yaml").read_text())["range_counts"]
bounds = []
for name in JOINTS:
    axis = axes[name]
    if axis["sign"] is None or axis["zero_counts"] is None:
        print(f"Unverified mapping: excluding {name} from travel checks")
        bounds.append([-np.inf, np.inf])
        continue
    delta = (np.asarray(limits[name]) - axis["zero_counts"] + 2048) % 4096 - 2048
    bounds.append(sorted(axis["sign"] * delta * (2 * np.pi / 4096)))
low, high = np.array(bounds).T

def run(seed, mode, motion, value):
    spec = mj.MjSpec.from_file(str(scene))
    spec.option.timestep = 0.005
    bam = load_model("src/mjlab_microduck/robot/hd1910/1910_m6.json")
    bam.actuator.kp = 5.0
    bam.actuator.vin = 7.7
    names = [a.name for a in spec.actuators]
    assert names == list(JOINTS)
    for a in spec.actuators:
        a.set_to_motor()
        a.ctrllimited = False
        a.forcelimited = True
        ceiling = 8.0 * bam.kt.value / bam.R.value
        a.forcerange = [-ceiling, ceiling]
    for j in spec.joints:
        if j.name in names:
            j.damping = np.zeros((3, 1))
            j.frictionloss = 0.0
            j.solref_friction = [-5e4, -2e2]
            j.solimp_friction = [.99, .9999, .001, .5, 2]
    for geom in spec.geoms:
        if geom.name.endswith("_collision"):
            foot = geom.name in ("left_foot_collision", "right_foot_collision")
            geom.condim = 3 if foot else 1
            if foot:
                geom.priority = 1
                geom.friction = [1.0, 0.005, 0.0001]
    model = spec.compile()
    data = mj.MjData(model)
    drive = MujocoController(bam, names, model, data, vin_drop_gain=.1, vin_min=7.0)
    data.qpos[2] = .105
    data.qpos[drive.qpos_indexes] = HOME
    mj.mj_forward(model, data)
    drive.reset(data.qpos)
    bam.actuator.q_target_smooth = HOME.astype(float).copy()
    # Nominal printed-bearing torques from the HD-1910 training task, in Nm.
    bearing_by_name = {"left_ankle": .010, "right_ankle": .010, "head_yaw": .006,
                       "head_roll": .006, "mouth": .003, "head_pitch": 0., "neck_pitch": 0.}
    bearing = np.array([bearing_by_name.get(name, .015) for name in names])
    rng = np.random.default_rng(seed)
    delay = [HOME.copy() for _ in range(7)]
    previous = np.zeros(15)
    tick_rad = 2 * np.pi / 4096
    initial = np.rint(HOME / tick_rad) * tick_rad
    last_q = initial.copy()
    rate_only = mode == "rate_only"
    lower = np.full_like(low, -np.inf) if rate_only else low
    upper = np.full_like(high, np.inf) if rate_only else high
    filt = SafetyFilter(SafetyLimits(lower, upper), initial, JOINTS)
    settle_ticks = round(args.settle_seconds / .020)
    # turn.step sets its own time and yaw tolerances. The extra tick reaches the timeout.
    angle = math.radians(value) if motion == "turn" else 0.
    motion_ticks = math.ceil((2 + 4 * abs(angle)) / .020) + 1 if motion == "turn" else 100
    requested = np.zeros(3)
    yaw = 0.
    travel = 0.
    reason = ""
    for phase, length in [("stand", 150), (motion, motion_ticks), ("settle", settle_ticks)]:
        last_yaw = yaw
        start_xy = data.qpos[:2].copy()
        errors = []
        limited_ticks = 0
        nearest = np.full(15, np.inf)
        peak_tilt = 0.0
        still_since = None
        settled_at = None
        for tick in range(length):
            rot = data.body("trunk_base").xmat.reshape(3, 3)
            gravity = -rot[2].copy()
            tilt_rad = np.arccos(np.clip(-gravity[2], -1, 1))
            tilt = np.degrees(tilt_rad)
            peak_tilt = max(peak_tilt, tilt)
            if tilt > 45:
                break
            gyro = data.sensor("imu_ang_vel").data
            # Match the ROS sensor's gravity-compensated body gyro heading.
            roll = math.atan2(-gravity[1], -gravity[2])
            pitch = math.asin(np.clip(gravity[0], -1., 1.))
            yaw_rate = (gyro[1] * math.sin(roll) + gyro[2] * math.cos(roll)) / math.cos(pitch)
            next_yaw = yaw + .020 * yaw_rate
            if phase == "settle" and tick >= 10 and settled_at is None:
                if stand.settled(tilt_rad, gyro):
                    if still_since is None:
                        still_since = tick
                    if tick - still_since >= 10:
                        settled_at = tick * .020
                else:
                    still_since = None
            if phase == "walk":
                requested[0] = value
            elif phase == "turn":
                rate, travel, reason = turn.step(angle, tick * .020, next_yaw, last_yaw, travel)
                last_yaw = next_yaw
                if reason:
                    # The first stop target uses the previous twist scaled by 0.9.
                    # Settle tick 0 will consume this sensor frame.
                    break
                requested[2] = rate
            yaw = next_yaw
            twist = requested * max(0., 1 - (tick + 1) / 10) if phase == "settle" else requested
            q = np.rint(data.qpos[drive.qpos_indexes] / tick_rad) * tick_rad
            qdot = ((q - last_q + np.pi) % (2 * np.pi) - np.pi) / 0.020
            last_q = q
            obs = observation(gyro, gravity, names,
                              q, qdot,
                              previous, twist, np.zeros(4), np.zeros(6), 0.)
            previous = policy.run(None, {policy.get_inputs()[0].name: obs[None, :]})[0].reshape(15)
            target = HOME + previous
            assert np.isfinite(target).all()
            if phase == "stand":
                target = initial + min(1., tick / 50) * (target - initial)
            within = np.clip(target, low, high)
            errors.append(np.abs(target - within))
            nearest = np.minimum(nearest, np.minimum(target - low, high - target))
            if mode in ("deployed", "rate_only"):
                command = filt.filter(target, np.ones(15, dtype=bool))
                limited_ticks += int(np.any(np.abs(command - np.clip(target, lower, upper)) > 1e-6))
            else:
                command = within if mode == "travel_only" else target
            command = np.rint(command / tick_rad) * tick_rad
            for _ in range(4):
                delay = delay[1:] + [command.copy()]
                drive.q_target[:] = delay[-1 - rng.integers(3, 7)]
                drive.update()
                model.dof_frictionloss[drive.dof_indexes] += bearing
                mj.mj_step(model, data)
            mj.mj_forward(model, data)
        error = np.array(errors).reshape(-1, 15)
        label = "walk_speed" if motion == "walk" else "turn_deg"
        print(f"seed={seed} {label}={value:.2f} filter={mode} {phase} ticks={len(error)}/{length} "
              f"ticks_outside={np.any(error > 0, axis=1).sum()} max_tilt_deg={peak_tilt:.2f} "
              f"rate_limited_ticks={limited_ticks} dx_m={data.qpos[0]-start_xy[0]:.3f} "
              f"dy_m={data.qpos[1]-start_xy[1]:.3f} nearest={names[int(nearest.argmin())]} "
              f"margin_deg={np.degrees(nearest.min()):.2f}")
        if phase == "turn":
            print(f"  turn_result={reason or 'tilt limit'} travel_deg={math.degrees(travel):.2f}")
        if phase == "settle":
            print("  first_settled_s=" + ("unobserved" if settled_at is None else f"{settled_at:.2f}"))
        for i, name in enumerate(names):
            exceeded = error[:, i] > 0
            if exceeded.any():
                print(f"  {name} ticks={exceeded.sum()} peak_excess_deg={np.degrees(error[:, i].max()):.2f}")
        if len(error) < length and not (phase == "turn" and reason):
            break

for seed in range(args.seeds):
    for command in args.turn_deg or args.speeds or [.10, .15, .20]:
        for mode in args.filters:
            run(seed, mode, "turn" if args.turn_deg else "walk", command)
