"""Policy test for the bench dashboard: run a Pollen-style ONNX walking policy (e.g. official velstand.onnx)
on the real duck, step by step.

Contract (read from the ONNX metadata, checked against the input size):
  obs = [gyro 3, projected gravity 3, q - HOME (n), qdot (n), previous action (n), twist 3, head 4, body 6 (+ mouth 1)]
  target = HOME + action_scale * action, 50 Hz. Joint order = metadata joint_names (never servo IDs).
  Upright projected gravity = [0, 0, -1]; gyro in rad/s, both in the trunk frame (x forward, z up).

Mapping servo counts <-> model radians, per joint (saved in calibration.json "policy_map"):
  q = sign * (raw - zero) * 2pi / 4096,  zero = home_raw - sign * HOME * 4096 / 2pi
  home_raw is captured with the duck posed like the policy's HOME picture; sign is checked with a nudge.
IMU mount (calibration.json "imu_mount"): R maps sensor axes to trunk axes, from two still poses
  (upright, then nose down). The IMU must be fixed to the trunk.

Modes: idle -> shadow (policy runs on real inputs, nothing moves) -> live (torque on, in the air first).
Live safety: 1 s blend from the current pose, clamp to the calibrated range, rate limit per tick, command
expiry (no heartbeat for 0.5 s -> zero command), tilt > 45 deg for 3 ticks -> torque off, 3 ticks with
a silent servo -> stop and hold.
"""

import math
import secrets
import threading
import time

import numpy as np
from policy_trace import PolicyTrace

COUNTS_PER_RAD = 4096 / (2 * math.pi)
DT = 0.02  # 50 Hz
# Live motion settings (changeable from the page while running). Defaults are slow on purpose.
DEFAULT_SETTINGS = {
    "max_speed_dps": 60.0,  # per-joint speed cap, deg/s (was 344 deg/s = 0.12 rad/tick)
    "smooth": 0.2,          # low-pass on targets: 1 = none, smaller = smoother (0.2 at 50 Hz ~ 0.08 s lag)
    "action_scale": 1.0,    # x the policy's own action scale: < 1 = smaller moves around HOME
    "blend_s": 2.0,         # fade-in from the current pose to the policy, seconds
    "max_accel_dps2": 600.0,  # per-joint acceleration cap, deg/s^2: speeds up and brakes smoothly (600 = 0.1 s to 60 deg/s)
    "deadband_deg": 0.5,    # target changes smaller than this are ignored: stops the buzz from tiny policy jitter
}
SETTING_LIMITS = {"max_speed_dps": (5.0, 344.0), "smooth": (0.05, 1.0), "action_scale": (0.1, 1.0), "blend_s": (0.5, 10.0),
                  "max_accel_dps2": (50.0, 20000.0), "deadband_deg": (0.0, 3.0)}
EXPIRY_S = 0.5
TILT_LIMIT_DEG = 45.0
# Joint ranges of the sim model the policy was trained on (model/mickeyduck/robot_walk.xml), radians.
SIM_RANGE = {
    "left_hip_yaw": (-0.436332, 0.523599), "left_hip_roll": (-0.383972, 0.383972), "left_hip_pitch": (-1.570796, 1.570796),
    "left_knee": (-1.570796, 1.570796), "left_ankle": (-1.570796, 1.570796), "neck_pitch": (-1.570796, 1.047198),
    "head_pitch": (-1.570796, 1.570796), "head_yaw": (-2.967060, 2.967060), "head_roll": (-0.436332, 0.436332),
    "right_hip_yaw": (-0.523599, 0.436332), "right_hip_roll": (-0.383972, 0.383972), "right_hip_pitch": (-1.570796, 1.570796),
    "right_knee": (-1.570796, 1.570796), "right_ankle": (-1.570796, 1.570796), "mouth": (-0.087266, 0.523599),
}
HOME_WINDOW = 0.5  # rad (29 deg): first tests keep every target within this of HOME (many legs have no recorded range)
CMD_LIMITS = {"vx": 0.15, "vy": 0.10, "wz": 0.6}  # conservative first-test limits (training used up to 0.4/0.3/1.0)


class PolicyModel:
    def __init__(self, path):
        import onnx
        import onnxruntime as ort

        meta = {p.key: p.value for p in onnx.load(path).metadata_props}
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 1
        self.sess = ort.InferenceSession(path, opts, providers=["CPUExecutionProvider"])
        self.input = self.sess.get_inputs()[0].name
        self.obs_len = int(self.sess.get_inputs()[0].shape[1])
        self.act_len = int(self.sess.get_outputs()[0].shape[1])
        self.path = path
        self.joints = meta["joint_names"].split(",")
        self.home = np.array([float(v) for v in meta["default_joint_pos"].split(",")])
        self.scale = float(meta.get("action_scale", "1.0"))
        self.obs_names = meta.get("observation_names", "").split(",")
        n = len(self.joints)
        self.mouth_cmd = "mouth_command" in self.obs_names
        expected = 6 + 3 * n + 3 + 4 + 6 + (1 if self.mouth_cmd else 0)
        if n != self.act_len or len(self.home) != n or expected != self.obs_len:
            raise ValueError(f"unexpected policy layout: {n} joints, {self.act_len} actions, obs {self.obs_len} (expected {expected})")

    def info(self):
        return {"path": self.path, "obs_len": self.obs_len, "act_len": self.act_len, "joints": self.joints,
                "home_deg": [round(math.degrees(h), 1) for h in self.home], "action_scale": self.scale,
                "mouth_command": self.mouth_cmd}

    def build_obs(self, gyro, grav, q, qd, prev, twist):
        parts = [gyro, grav, q - self.home, qd, prev, twist, np.zeros(4), np.zeros(6)]
        if self.mouth_cmd:
            parts.append(np.zeros(1))
        return np.concatenate(parts).astype(np.float32)[None, :]

    def act(self, obs):
        return self.sess.run(None, {self.input: obs})[0][0].astype(float)


def imu_mount_from_poses(up_upright, up_nose_down):
    """R (rows = trunk x, y, z in sensor coordinates) from the 'up' vector seen in two still poses."""
    z = np.asarray(up_upright, float)
    z /= np.linalg.norm(z)
    u2 = np.asarray(up_nose_down, float)
    u2 /= np.linalg.norm(u2)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(z @ u2)))))
    if tilt < 10:
        raise ValueError(f"only {tilt:.0f} deg between the two poses: tilt the nose down more (20-40 deg)")
    perp = u2 - (u2 @ z) * z
    x = -perp / np.linalg.norm(perp)  # nose down: 'up' leans toward the back (-x)
    y = np.cross(z, x)
    return np.vstack([x, y, z]), tilt


class PolicyRunner:
    """hw: read_positions(ids) -> {id: raw|None}; write_goals({id: raw}); torque(ids, on); imu() -> (t, gyro3, up3)."""

    def __init__(self, hw, load_calib, save_calib, cal_lock):
        self.hw, self.load_calib, self.save_calib, self.cal_lock = hw, load_calib, save_calib, cal_lock
        self.model = None
        self.mode = "idle"
        self.thread = None
        self.lock = threading.Lock()
        self.command_lock = threading.Lock()
        self.command_token = None
        self.command_generation = 0
        self.cmd = {"vx": 0.0, "vy": 0.0, "wz": 0.0}
        self.heartbeat = 0.0
        self.status = {}
        self.fault = None
        self.imu_capture = {}
        self._id_table = []
        self.settings = dict(DEFAULT_SETTINGS)
        self.trace = PolicyTrace()

    # ---------- setup ----------

    def load(self, path, id_of):
        """id_of(joint name) -> servo ID (from the dashboard's joint map)."""
        if self.mode != "idle":
            raise ValueError("stop the policy first")
        model = PolicyModel(path)
        table = [(n, id_of(n)) for n in model.joints]
        if any(sid is None for _, sid in table):
            raise ValueError(f"no servo ID for {[n for n, sid in table if sid is None]}")
        self.model, self._id_table = model, table
        return {"msg": f"loaded {path.split('/')[-1]}: {self.model.obs_len} inputs, {self.model.act_len} joints", **self.model.info()}

    def mapping(self):
        """{name: (id, sign, zero)} for joints with a captured HOME, else missing."""
        pm = self.load_calib().get("policy_map", {})
        out = {}
        for i, (name, sid) in enumerate(self._table):
            e = pm.get(name)
            if e and "home_raw" in e:
                sign = int(e.get("sign", 1))
                out[name] = (sid, sign, e["home_raw"] - sign * self.model.home[i] * COUNTS_PER_RAD)
        return out

    def capture_home(self):
        if self.mode != "idle":
            raise ValueError("stop the policy first")
        table = self._table
        raw = self.hw.read_positions([sid for _, sid in table])
        missing = [n for n, sid in table if raw.get(sid) is None]
        if missing:
            raise RuntimeError(f"no reading from {missing}: not saved")
        with self.cal_lock:
            c = self.load_calib()
            pm = c.setdefault("policy_map", {})
            for name, sid in table:
                e = pm.setdefault(name, {"sign": 1})
                e.update({"id": sid, "home_raw": raw[sid], "home_captured": time.strftime("%Y-%m-%d %H:%M:%S")})
            self.save_calib(c)
        return {"msg": f"HOME captured for {len(table)} joints (signs unchanged: check each with Nudge)"}

    def set_sign(self, name, sign):
        if sign not in (1, -1):
            raise ValueError("sign must be 1 or -1")
        with self.cal_lock:
            c = self.load_calib()
            e = c.setdefault("policy_map", {}).setdefault(name, {})
            e.update({"sign": sign, "sign_checked": time.strftime("%Y-%m-%d %H:%M:%S")})
            self.save_calib(c)
        return {"msg": f"{name}: sign {sign:+d} saved"}

    def nudge(self, name, deg=12.0):
        """Torque on, move this joint +deg in the model's direction (by the current sign), back, torque off."""
        if self.mode != "idle":
            raise ValueError("stop the policy first")
        sid = dict(self._table)[name]
        sign = int(self.load_calib().get("policy_map", {}).get(name, {}).get("sign", 1))
        p0 = self.hw.read_positions([sid]).get(sid)
        if p0 is None:
            raise RuntimeError(f"{name} (ID {sid}) does not answer")
        delta = round(sign * math.radians(deg) * COUNTS_PER_RAD)
        lo, hi = self.hw.limits(sid)
        goal = max(lo, min(hi, p0 + delta))
        if abs(goal - p0) < abs(delta) / 2:
            raise ValueError(f"{name} is at the edge of its range ({lo}..{hi}); move it toward the middle first")
        try:
            self.hw.write_goals({sid: p0})
            self.hw.torque([sid], True)
            for k in range(1, 16):  # 0.3 s out
                self.hw.write_goals({sid: round(p0 + (goal - p0) * k / 15)})
                time.sleep(0.02)
            time.sleep(0.8)
            for k in range(14, -1, -1):
                self.hw.write_goals({sid: round(p0 + (goal - p0) * k / 15)})
                time.sleep(0.02)
            time.sleep(0.2)
        finally:
            self.hw.torque([sid], False)
        return {"msg": f"{name} (ID {sid}) moved {deg:+.0f} deg with sign {sign:+d} and back. "
                       f"Same way as the red part in the picture? If not, flip the sign."}

    def capture_imu(self, which):
        t, _, up = self.hw.imu()
        if up is None or time.time() - t > 0.2:
            raise RuntimeError("IMU not reading")
        self.imu_capture[which] = np.asarray(up, float)
        if which == "upright" or "upright" not in self.imu_capture:
            return {"msg": f"IMU {which} captured. Now tilt the duck nose down 20-40 deg, hold still, capture again."}
        R, tilt = imu_mount_from_poses(self.imu_capture["upright"], self.imu_capture["nose_down"])
        with self.cal_lock:
            c = self.load_calib()
            c["imu_mount"] = {"R": [[round(float(v), 5) for v in row] for row in R], "tilt_deg": round(tilt, 1),
                              "time": time.strftime("%Y-%m-%d %H:%M:%S")}
            self.save_calib(c)
        return {"msg": f"IMU mount saved (poses {tilt:.0f} deg apart)", "R": c["imu_mount"]["R"]}

    def imu_R(self):
        m = self.load_calib().get("imu_mount")
        return None if not m else np.array(m["R"], float)

    # ---------- run ----------

    @property
    def _table(self):
        if not self.model:
            raise ValueError("load a policy first")
        return self._id_table

    def start(self, mode):
        if mode not in ("shadow", "live"):
            raise ValueError("mode must be shadow or live")
        if self.mode != "idle":
            raise ValueError(f"already running ({self.mode})")
        if self.thread is not None and self.thread.is_alive():
            raise ValueError("previous policy thread is still stopping")
        mp = self.mapping()
        missing = [n for n, _ in self._table if n not in mp]
        if missing:
            raise ValueError(f"no HOME captured for {missing}")
        R = self.imu_R()
        if R is None:
            raise ValueError("IMU mount not captured (step 2)")
        if mode == "live":
            unchecked = [n for n, _ in self._table if "sign_checked" not in self.load_calib()["policy_map"].get(n, {})]
            if unchecked:
                raise ValueError(f"signs not confirmed for {unchecked} (Nudge, then press OK or Flip)")
        with self.command_lock:
            if self.mode != "idle":
                raise ValueError(f"already running ({self.mode})")
            if self.thread is not None and self.thread.is_alive():
                raise ValueError("previous policy thread is still stopping")
            self.fault = None
            with self.lock:
                self.status = {}
            self.cmd = {"vx": 0.0, "vy": 0.0, "wz": 0.0}
            self.heartbeat = time.time()
            self.command_token = secrets.token_urlsafe(24)
            self.command_generation += 1
            generation = self.command_generation
            token = self.command_token
            self.mode = mode
            self.thread = threading.Thread(target=self._loop, args=(mode, mp, R), daemon=True)
            self.thread.start()
        return {"command_token": token, "command_generation": generation, "msg": f"policy {mode} started" + (" (nothing moves)" if mode == "shadow" else f": torque on, fade-in {self.settings['blend_s']:g} s, max {self.settings['max_speed_dps']:g} deg/s, smoothing {self.settings['smooth']:g}, accel {self.settings['max_accel_dps2']:g} deg/s2, deadband {self.settings['deadband_deg']:g} deg, action x{self.settings['action_scale']:g}")}

    def _require_owner(self, token):
        if (self.mode == "idle" or not isinstance(token, str) or not self.command_token
                or not secrets.compare_digest(token, self.command_token)):
            raise ValueError("command belongs to another or expired run; use the token returned by start")

    def set_settings(self, command_token=None, **kw):
        with self.command_lock:
            if self.mode != "idle":
                self._require_owner(command_token)
            for k, v in kw.items():
                if k not in SETTING_LIMITS:
                    raise ValueError(f"unknown setting {k}")
                lo, hi = SETTING_LIMITS[k]
                self.settings[k] = max(lo, min(hi, float(v)))
        return {"msg": "settings: " + ", ".join(f"{k} {v:g}" for k, v in self.settings.items()), "settings": self.settings}

    def set_cmd(self, vx=0.0, vy=0.0, wz=0.0, command_token=None):
        with self.command_lock:
            self._require_owner(command_token)
            values = dict(vx=float(vx), vy=float(vy), wz=float(wz))
            if not all(math.isfinite(v) for v in values.values()):
                raise ValueError("command must be finite")
            self.cmd = {k: max(-CMD_LIMITS[k], min(CMD_LIMITS[k], v)) for k, v in values.items()}
            self.heartbeat = time.time()
            return {"cmd": dict(self.cmd)}

    def stop(self):
        with self.command_lock:
            mode, self.mode = self.mode, "idle"
            self.command_token = None
        if self.thread:
            self.thread.join(timeout=1)
        return {"msg": f"policy stopped ({mode})" + ("; servos hold their last target" if mode == "live" else "")}

    def estop(self):
        with self.command_lock:
            self.mode = "idle"
            self.command_token = None
        ids = [sid for _, sid in self._id_table] if self.model else []
        self.hw.torque(self.hw.all_ids(), False)
        if self.thread:
            self.thread.join(timeout=1)
        return {"msg": f"E-STOP: torque off on all servos ({len(self.hw.all_ids())})", "policy_ids": ids}

    def _loop(self, mode, mp, R):
        m = self.model
        names = m.joints
        ids = [mp[n][0] for n in names]
        sign = np.array([mp[n][1] for n in names], float)
        zero = np.array([mp[n][2] for n in names], float)
        lims = [self.hw.limits(sid) for sid in ids]
        lo = np.array([lim[0] for lim in lims], float)
        hi = np.array([lim[1] for lim in lims], float)
        q_lo = np.array([max(SIM_RANGE.get(n, (-9, 9))[0], m.home[i] - HOME_WINDOW) for i, n in enumerate(names)])
        q_hi = np.array([min(SIM_RANGE.get(n, (-9, 9))[1], m.home[i] + HOME_WINDOW) for i, n in enumerate(names)])
        clamped = np.zeros(len(names), int)
        jit_pol = np.zeros(len(names))  # running mean of |change per tick| (rad): how much the policy target wiggles
        jit_out = np.zeros(len(names))  # same for what is sent to the servos
        prev_target = None
        to_rad = lambda raw: sign * (raw - zero) / COUNTS_PER_RAD  # noqa: E731
        to_raw = lambda q: zero + sign * q * COUNTS_PER_RAD  # noqa: E731
        prev = np.zeros(m.act_len)
        q_prev = None
        sent = None
        start_q = None
        silent, tilted, ticks, overruns = 0, 0, 0, 0
        t_start = time.perf_counter()
        self.trace.begin(mode=mode, policy_path=m.path, joint_names=list(names), servo_ids=ids,
                         home_rad=m.home.tolist(), sign=sign.tolist(), zero_raw=zero.tolist(),
                         settings=dict(self.settings), started_mono_s=t_start, nominal_dt_s=DT)
        deadline = t_start
        timing = {"read": [], "infer": [], "write": [], "tick": []}
        if mode == "live":
            raw0 = self.hw.read_positions(ids)
            if any(raw0.get(s) is None for s in ids):
                self._fault(mode, "a servo did not answer at start: not starting")
                return
            self.hw.write_goals({s: int(raw0[s]) for s in ids})
            self.hw.torque(ids, True)
            start_q = to_rad(np.array([raw0[s] for s in ids], float))
            filt = None
            held = None
            sent = start_q.copy()
            vel = np.zeros(len(ids))
        while self.mode == mode:
            deadline += DT
            t0 = time.perf_counter()
            raw = self.hw.read_positions(ids)
            t1 = time.perf_counter()
            if any(raw.get(s) is None for s in ids):
                silent += 1
                self.trace.append("read_error", tick_start_mono_s=t0, read_end_mono_s=t1,
                                  measured_raw=[raw.get(s) for s in ids], consecutive=silent)
                if silent >= 3:
                    self._fault(mode, f"servos {[s for s in ids if raw.get(s) is None]} silent for 3 ticks: stopped, holding")
                    break
                time.sleep(max(0.0, deadline - time.perf_counter()))
                continue
            silent = 0
            q = to_rad(np.array([raw[s] for s in ids], float))
            qd = np.zeros_like(q) if q_prev is None else (q - q_prev) / DT
            q_prev = q
            t_imu, gyro_s, up_s = self.hw.imu()
            imu_read_wall_s = time.time()
            if up_s is None or imu_read_wall_s - t_imu > 0.1:
                self.trace.append("imu_error", tick_start_mono_s=t0, read_end_mono_s=t1,
                                  imu_sample_wall_s=t_imu, imu_read_wall_s=imu_read_wall_s)
                self._fault(mode, "IMU stale for more than 0.1 s: stopped, holding")
                break
            up = np.asarray(up_s, float)
            grav = -(R @ up) / np.linalg.norm(up)
            gyro = R @ np.asarray(gyro_s, float)
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(-grav[2])))))
            with self.command_lock:
                expired = time.time() - self.heartbeat > EXPIRY_S
                c = {"vx": 0.0, "vy": 0.0, "wz": 0.0} if expired else dict(self.cmd)
            twist = np.array([c["vx"], c["vy"], c["wz"]])
            obs = m.build_obs(gyro, grav, q, qd, prev, twist)
            action = m.act(obs)
            t2 = time.perf_counter()
            cfg = dict(self.settings)
            target = m.home + m.scale * cfg["action_scale"] * action
            sample = dict(tick=ticks+1, tick_start_mono_s=t0, read_end_mono_s=t1,
                          infer_end_mono_s=t2, elapsed_s=t0-t_start,
                          imu_sample_wall_s=t_imu, imu_read_wall_s=imu_read_wall_s,
                          gyro_rad_s=gyro.tolist(), gravity=grav.tolist(), tilt_deg=tilt,
                          command=c, command_expired=expired, settings=cfg,
                          measured_raw=[raw[s] for s in ids], q_rad=q.tolist(), qd_rad_s=qd.tolist(),
                          policy_action=action.tolist(), policy_target_rad=target.tolist(),
                          goal_raw=None, goal_rad=None, goal_written=False)
            prev = action
            if prev_target is not None:
                jit_pol += 0.05 * (np.abs(target - prev_target) - jit_pol)
            prev_target = target
            if mode == "live":
                tilted = tilted + 1 if tilt > TILT_LIMIT_DEG else 0
                if tilted >= 3:
                    self.hw.torque(self.hw.all_ids(), False)
                    self.trace.append("tick", **sample, write_end_mono_s=time.perf_counter(), torque_off=True)
                    self._fault(mode, f"tilt {tilt:.0f} deg > {TILT_LIMIT_DEG:.0f} for 3 ticks: torque off")
                    break
                a = min(1.0, (t0 - t_start) / cfg["blend_s"])
                safe = np.clip(target, q_lo, q_hi)
                clamped += (safe != target)
                db = math.radians(cfg["deadband_deg"])  # 1. deadband: hold the target until it moves more than db
                held = safe.copy() if held is None else np.where(np.abs(safe - held) > db, safe, held)
                filt = held if filt is None else filt + cfg["smooth"] * (held - filt)  # 2. low-pass
                want = start_q + a * (filt - start_q)  # 3. fade-in
                vmax, amax = math.radians(cfg["max_speed_dps"]), math.radians(cfg["max_accel_dps2"])
                err = want - sent  # 4. speed + acceleration limit, braking in time (no overshoot)
                v_des = np.sign(err) * np.minimum(vmax, np.minimum(np.abs(err) / DT, np.sqrt(2 * amax * np.abs(err))))
                vel = vel + np.clip(v_des - vel, -amax * DT, amax * DT)
                old = sent
                goal_raw = np.clip(to_raw(sent + vel * DT), lo, hi)
                sent = to_rad(goal_raw)
                vel = (sent - old) / DT  # what was really sent (after the range clip)
                jit_out += 0.05 * (np.abs(sent - old) - jit_out)
                written_raw = np.rint(goal_raw).astype(int)
                self.hw.write_goals(dict(zip(ids, written_raw)))
                written_deg = np.degrees(to_rad(written_raw))
                sample.update(goal_raw=written_raw.tolist(), goal_rad=to_rad(written_raw).tolist(), goal_written=True)
            t3 = time.perf_counter()
            self.trace.append("tick", **sample, write_end_mono_s=t3, torque_off=False)
            ticks += 1
            for k, v in (("read", t1 - t0), ("infer", t2 - t1), ("write", t3 - t2), ("tick", t3 - t0)):
                timing[k].append(v)
                del timing[k][:-100]
            if time.perf_counter() > deadline:
                overruns += 1
            if ticks % 5 == 0:
                with self.lock:
                    self.status = {
                        "ticks": ticks, "overruns": overruns, "running_s": round(t3 - t_start, 1),
                        "rate_hz": round(ticks / max(1e-6, t3 - t_start), 1),
                        "ms": {k: [round(1000 * float(np.median(v)), 1), round(1000 * max(v), 1)] for k, v in timing.items()},
                        "gravity": [round(float(v), 3) for v in grav], "gyro": [round(float(v), 3) for v in gyro],
                        "tilt_deg": round(tilt, 1), "cmd": c, "cmd_expired": expired,
                        "joints": [{"name": n, "q_deg": round(math.degrees(q[i]), 1), "home_deg": round(math.degrees(m.home[i]), 1),
                                    "goal_raw": int(written_raw[i]) if mode == "live" else None,
                                    "goal_deg": round(float(written_deg[i]), 3) if mode == "live" else None,
                                    "target_deg": round(math.degrees(target[i]), 1), "action": round(float(action[i]), 3),
                                    "wiggle_dps": round(math.degrees(jit_pol[i]) / DT, 1), "sent_dps": round(math.degrees(jit_out[i]) / DT, 1)}
                                   for i, n in enumerate(names)],
                        "clamped_ticks": {n: int(clamped[i]) for i, n in enumerate(names) if clamped[i]},
                        "max_action": round(float(np.max(np.abs(action))), 3),
                        "max_target_minus_q_deg": round(math.degrees(float(np.max(np.abs(target - q)))), 1),
                    }
            time.sleep(max(0.0, deadline - time.perf_counter()))
            if time.perf_counter() - deadline > 5 * DT:
                deadline = time.perf_counter()  # far behind (e.g. a USB hiccup): restart the schedule
        if self.mode == mode:
            self.mode = "idle"
        self.trace.append("end", mode=self.mode, fault=self.fault)

    def _fault(self, mode, why):
        with self.command_lock:
            self.fault = why
            self.mode = "idle"
            self.command_token = None
        self.trace.append("fault", mode=mode, reason=why)

    def trace_snapshot(self):
        if self.mode != "idle" or (self.thread is not None and self.thread.is_alive()):
            raise ValueError("stop the policy before exporting the trace")
        return self.trace.snapshot()

    def summary(self):
        with self.lock:
            st = dict(self.status)
        c = self.load_calib()
        pm, im = c.get("policy_map", {}), c.get("imu_mount")
        return {"mode": self.mode, "fault": self.fault, "model": self.model.info() if self.model else None,
                "command_generation": self.command_generation,
                "map": {n: {k: pm[n].get(k) for k in ("id", "sign", "home_raw", "home_captured", "sign_checked")} for n in pm},
                "imu_mount": im, "imu_capture": sorted(self.imu_capture), "cmd_limits": CMD_LIMITS, "settings": self.settings, "setting_limits": SETTING_LIMITS, "status": st}
