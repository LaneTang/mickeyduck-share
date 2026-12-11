"""Sim backend for the desk-ArUco task (see TASK_DESK_ARUCO.md).

The executor talks to a backend with the same interface the real robot will have:
    command(vx, vy, wz, head)   head = (neck_pitch, head_pitch, head_yaw, head_roll) deltas from HOME
    step()                      advance one control tick (0.02 s)
    read() -> Sensors           camera image (distorted, like the real lens), ToF 8x8, IMU, joints
Ground truth (truth()) is for scoring only. The executor must never use it.

Walking uses the trained policy inside mjlab (same observations, motor model and delays as in
training). Camera images and ToF rays are computed on a CPU copy of the GPU state.

Run inside microduck_rl:
    MUJOCO_GL=egl uv run --with opencv-python-headless python <share>/executor/<script>.py
"""
from __future__ import annotations

import math
import os
import tempfile
from dataclasses import asdict, dataclass, field
from pathlib import Path

import cv2
import mujoco
import numpy as np
import torch
import yaml

import mjlab_microduck.tasks  # noqa: F401  (registers tasks)
from mjlab.entity import EntityCfg
from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import MjlabOnPolicyRunner, RslRlVecEnvWrapper
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg, load_runner_cls

SHARE = Path(__file__).resolve().parents[1]
CAM_YAML = SHARE / "config/camera_aruco/camera_intrinsics.yaml"
ARUCO_YAML = SHARE / "config/camera_aruco/aruco_config.yaml"
TASK = "Mjlab-Velocity-Flat-MickeyDuck-HD1910"
DT = 0.02

# --- Scene constants (TASK_DESK_ARUCO.md) ---
DESK_HALF = 0.75
TAG_ID = 1
TAG_X = 0.55
TAG_MARGIN = 0.03  # assumed white paper margin around the black square
TETHER_EXIT_TRUNK = np.array([-0.06, 0.0, 0.04])  # assumed cable exit on the trunk back (trunk frame)


def load_camera():
    c = yaml.safe_load(CAM_YAML.read_text())
    K = np.array(c["camera_matrix"]["data"], dtype=np.float64).reshape(3, 3)
    D = np.array(c["distortion_coefficients"]["data"], dtype=np.float64)
    return K, D, int(c["image_width"]), int(c["image_height"])


def load_aruco():
    a = yaml.safe_load(ARUCO_YAML.read_text())
    return a["dictionary"], float(a["marker_size"])


from camera_mount import Q_FWD_CAM, R_FWD_CAM, _mat2quat, _quat_mul  # noqa: E402,F401  (shared with perception.py)


def make_tag_png(path: Path, dictionary: str, marker_size: float, margin: float, px_per_m: int = 4000):
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
    side = int(round(marker_size * px_per_m))
    m = int(round(margin * px_per_m))
    marker = cv2.aruco.generateImageMarker(d, TAG_ID, side)
    img = np.full((side + 2 * m, side + 2 * m), 255, np.uint8)
    img[m:m + side, m:m + side] = marker
    cv2.imwrite(str(path), img)
    return (side + 2 * m) / px_per_m  # paper side length (m)


def tag_spec(png: Path, paper: float) -> mujoco.MjSpec:
    """Static tag: textured plane (group 0, rendered) + thin box backing (group 1, ToF/touch)."""
    s = mujoco.MjSpec()
    tex = s.add_texture(name="aruco_tex", type=mujoco.mjtTexture.mjTEXTURE_2D, file=str(png))
    mat = s.add_material(name="aruco_mat")
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "aruco_tex"
    mat.texrepeat = [1, 1]
    mat.texuniform = False
    half = paper / 2
    body = s.worldbody.add_body(name="tag", pos=[TAG_X, 0.0, half], mocap=True)
    # Plane normal (local z) = -x world; local y = +z world (image up); local x = -y world.
    R = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]], dtype=np.float64)
    body.add_geom(name="tag_face", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[half, half, 0.01],
                  quat=_mat2quat(R), material="aruco_mat", contype=0, conaffinity=0, group=0,
                  pos=[-0.0006, 0, 0])
    body.add_geom(name="tag_board", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.0015, half, half],
                  pos=[0.001, 0, 0], rgba=[0.95, 0.95, 0.95, 1], contype=0, conaffinity=0, group=1)
    # A small foot so it looks like it stands on the desk.
    body.add_geom(name="tag_foot", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.04, 0.06, 0.004],
                  pos=[0.04, 0, -half + 0.004], rgba=[0.3, 0.3, 0.3, 1], contype=0, conaffinity=0, group=1)
    return s


@dataclass
class Sensors:
    t: float
    image: np.ndarray | None          # HxWx3 uint8 (distorted like the real lens), None if no new frame
    image_t: float                    # capture time of `image`
    tof: np.ndarray                   # 8x8 distances (m), np.inf = no return
    imu_quat: np.ndarray              # wxyz, BNO055-like fused orientation (yaw drifts)
    imu_gyro: np.ndarray              # rad/s, body frame
    joint_pos: np.ndarray             # 15, policy order (encoders)
    joint_names: list = field(default_factory=list)


@dataclass
class Truth:
    t: float
    trunk_pos: np.ndarray
    yaw: float
    mouth_tip: np.ndarray
    speed: float
    fell: bool
    touched_tag: bool
    tag_pose: tuple = (TAG_X, 0., 0.)


class SimBackend:
    def __init__(self, checkpoint: str, seed: int = 0, tether: bool = True, camera_hz: float = 25.0,
                 device: str = "cuda:0", task: str = TASK, continuous: bool = False):
        self.rng = np.random.default_rng(seed)
        torch.manual_seed(seed)
        self.device = device
        self.K, self.D, self.W, self.H = load_camera()
        self.dictionary, self.marker_size = load_aruco()
        self._tmp = Path(tempfile.mkdtemp(prefix="desk_aruco_"))
        png = self._tmp / f"aruco_{self.dictionary}_{TAG_ID}.png"
        paper = make_tag_png(png, self.dictionary, self.marker_size, TAG_MARGIN)

        cfg = load_env_cfg(task, play=True)
        cfg.scene.num_envs = 1
        cfg.episode_length_s = 1e6
        for k in ("push_robot",):
            cfg.events.pop(k, None)
        cfg.terminations.pop("time_out", None)
        cfg.terminations.pop("out_of_terrain_bounds", None)
        if continuous:
            cfg.terminations = {}
        for k in ("head_pose_range", "standing_envs", "body_pose_range"):
            cfg.curriculum.pop(k, None)
        tw = cfg.commands["twist"]
        tw.rel_standing_envs = 0.0
        tw.rel_turn_in_place_envs = 0.0
        tw.resampling_time_range = (1e9, 1e9)
        for k in ("head_pose", "body_pose", "mouth"):
            if hasattr(cfg.commands[k], "resampling_time_range"):
                cfg.commands[k].resampling_time_range = (1e9, 1e9)
            if hasattr(cfg.commands[k], "ranges"):
                cfg.commands[k].ranges = tuple((0.0, 0.0) for _ in cfg.commands[k].ranges)

        robot_cfg = cfg.scene.entities["robot"]
        base_spec_fn = robot_cfg.spec_fn
        K, W, H = self.K, self.W, self.H

        def robot_spec():
            spec = base_spec_fn()
            site = next(s for s in spec.sites if s.name == "head_camera")
            cam = site.parent.add_camera(name="head_cam")
            cam.pos = list(site.pos)
            cam.quat = _quat_mul(site.quat, Q_FWD_CAM)
            cam.resolution = [W, H]
            cam.focal_pixel = [K[0, 0], K[1, 1]]
            # MuJoCo measures the principal offset opposite to OpenCV (checked with check_camera.py).
            cam.principal_pixel = [W / 2 - K[0, 2], H / 2 - K[1, 2]]
            cam.sensor_size = [W * 1e-5, H * 1e-5]
            return spec

        cfg.scene.entities = {
            "robot": type(robot_cfg)(**{**robot_cfg.__dict__, "spec_fn": robot_spec}),
            "tag": EntityCfg(spec_fn=lambda: tag_spec(png, paper)),
        }

        agent_cfg = load_rl_cfg(task)
        self.env = ManagerBasedRlEnv(cfg=cfg, device=device)
        self.wrapped = RslRlVecEnvWrapper(self.env, clip_actions=agent_cfg.clip_actions)
        if Path(checkpoint).suffix == ".onnx":
            import onnxruntime
            session = onnxruntime.InferenceSession(checkpoint, providers=["CPUExecutionProvider"])
            metadata = session.get_modelmeta().custom_metadata_map
            names = metadata.get("joint_names", "").split(",")
            if names != list(self.env.scene["robot"].joint_names):
                raise ValueError("ONNX joint order does not match simulation")
            input_name = session.get_inputs()[0].name

            def infer(observations):
                actor = observations["actor"].detach().cpu().numpy().astype(np.float32)
                output = session.run(None, {input_name: actor})[0]
                return torch.as_tensor(output, device=device)

            self.policy = infer
        else:
            runner = (load_runner_cls(task) or MjlabOnPolicyRunner)(self.wrapped, asdict(agent_cfg), device=device)
            runner.load(checkpoint, load_cfg={"actor": True}, strict=True, map_location=device)
            self.policy = runner.get_inference_policy(device=device)

        self.robot = self.env.scene["robot"]
        self.joint_names = list(self.robot.joint_names)
        self.trunk_id = self.robot.find_bodies("trunk_base")[0][0]
        self.twist = self.env.command_manager.get_term("twist")
        self.head = self.env.command_manager.get_term("head_pose")

        # CPU model for rendering / rays / contact checks.
        self.mjm = self.env.sim.mj_model
        self.mjd = mujoco.MjData(self.mjm)
        self.renderer = mujoco.Renderer(self.mjm, height=H, width=W)
        self.cam_id = mujoco.mj_name2id(self.mjm, mujoco.mjtObj.mjOBJ_CAMERA, "robot/head_cam")
        if self.cam_id < 0:
            self.cam_id = next(i for i in range(self.mjm.ncam) if self.mjm.camera(i).name.endswith("head_cam"))
        self.tof_site = next(i for i in range(self.mjm.nsite) if self.mjm.site(i).name.endswith("/tof") or self.mjm.site(i).name == "tof")
        self.mouth_site = next(i for i in range(self.mjm.nsite) if self.mjm.site(i).name.endswith("mouth_tip"))
        self.tag_geoms = [i for i in range(self.mjm.ngeom) if self.mjm.geom(i).name.endswith(("tag_board", "tag_foot"))]
        tag_body = next(i for i in range(self.mjm.nbody) if self.mjm.body(i).name.endswith("tag"))
        self.tag_body = tag_body
        self.tag_height = paper/2
        self.robot_geoms = [i for i in range(self.mjm.ngeom)
                            if self.mjm.geom_bodyid[i] != 0 and self.mjm.geom_bodyid[i] != tag_body
                            and self.mjm.geom_group[i] == 2]

        # Lens distortion map: for each distorted pixel, where it comes from in the pinhole render.
        u, v = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))
        pts = np.stack([u.ravel(), v.ravel()], 1).reshape(-1, 1, 2)
        und = cv2.undistortPoints(pts, self.K, self.D, P=self.K).reshape(H, W, 2)
        self._map_x, self._map_y = und[..., 0].astype(np.float32), und[..., 1].astype(np.float32)

        # ToF: 8x8 zones over 45x45 deg, one ray per zone centre (along the site's x = forward).
        a = np.deg2rad((np.arange(8) - 3.5) * 45.0 / 8)
        self._tof_dirs_site = np.array([[1.0, -math.tan(h), -math.tan(v)] for v in a for h in a])
        self._tof_dirs_site /= np.linalg.norm(self._tof_dirs_site, axis=1, keepdims=True)

        self.tether = tether
        self.camera_period = round(1.0 / camera_hz / DT)
        self._cmd = np.zeros(3)
        self._head = np.zeros(4)
        self.t = 0.0
        self._k = 0
        self._last_image = None
        self._last_image_t = -1.0
        self._touched = False
        self._yaw_drift_rate = 0.0
        self._tether_f0 = 0.0
        self.obs = None

    # ---------------- episode ----------------
    def reset(self, x: float, y: float, yaw: float, settle_s: float = 1.0,
              tag_pose=None, seed=None):
        if seed is not None:
            self.rng = np.random.default_rng(seed)
            torch.manual_seed(seed)
        with torch.inference_mode():
            self._reset(x, y, yaw, settle_s, tag_pose)

    def _reset(self, x, y, yaw, settle_s, tag_pose):
        self.wrapped.reset()
        tx, ty, heading = (TAG_X, 0., 0.) if tag_pose is None else tag_pose
        if not all(math.isfinite(v) for v in (tx, ty, heading)):
            raise ValueError("nonfinite tag pose")
        pose = torch.tensor([[tx, ty, self.tag_height, math.cos(heading/2), 0., 0., math.sin(heading/2)]],
                            dtype=torch.float32, device=self.device)
        self.env.scene["tag"].write_mocap_pose_to_sim(pose)
        z = float(self.robot.data.root_link_pos_w[0, 2])
        q = np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)])
        state = torch.tensor([[x, y, z, *q, 0, 0, 0, 0, 0, 0]], dtype=torch.float32, device=self.device)
        self.robot.write_root_state_to_sim(state)
        self.obs = self.wrapped.get_observations()
        self.t = 0.0
        self._k = 0
        self._touched = False
        self._last_image = None
        self._yaw_drift_rate = math.radians(self.rng.uniform(-2.0, 2.0)) / 60.0  # BNO055-ish: ±2 deg/min
        self._yaw_offset = self.rng.uniform(-math.pi, math.pi)  # IMU yaw zero is arbitrary
        self._tether_f0 = self.rng.uniform(0.1, 0.4) if self.tether else 0.0
        self.command(0, 0, 0, (0, 0, 0, 0))
        for _ in range(int(settle_s / DT)):
            self.step()
        self.t = 0.0
        self._sync_cpu()
        self._last_image = self._render()
        self._last_image_t = 0.

    # ---------------- control ----------------
    def command(self, vx, vy, wz, head=(0.0, 0.0, 0.0, 0.0)):
        self._cmd = np.array([vx, vy, wz], dtype=np.float64)
        self._head = np.asarray(head, dtype=np.float64)

    def _apply_tether(self):
        if not self.tether:
            return
        pos = self.robot.data.root_link_pos_w[0].cpu().numpy()
        quat = self.robot.data.root_link_quat_w[0].cpu().numpy()
        R = np.zeros(9); mujoco.mju_quat2Mat(R, quat.astype(np.float64)); R = R.reshape(3, 3)
        exit_w = pos + R @ TETHER_EXIT_TRUNK
        anchor = np.array([-DESK_HALF, exit_w[1], 0.0])  # cable goes over the desk edge behind the start area
        d = anchor - exit_w
        d[2] = min(d[2], 0.0)
        d /= max(np.linalg.norm(d), 1e-6)
        v = self.robot.data.root_link_lin_vel_w[0].cpu().numpy()
        f = self._tether_f0 * d - 0.3 * np.array([v[0], v[1], 0.0])  # pull + cable drag on the desk
        com = self.robot.data.body_com_pos_w[0, self.trunk_id].cpu().numpy() if hasattr(self.robot.data, "body_com_pos_w") else pos
        tau = np.cross(exit_w - com, f)
        nb = self.robot.num_bodies
        F = torch.zeros(1, nb, 3, device=self.device); T = torch.zeros(1, nb, 3, device=self.device)
        F[0, self.trunk_id] = torch.tensor(f, dtype=torch.float32)
        T[0, self.trunk_id] = torch.tensor(tau, dtype=torch.float32)
        self.robot.write_external_wrench_to_sim(F, T)

    def step(self):
        with torch.inference_mode():
            self.twist.vel_command_b[:] = torch.tensor(self._cmd, dtype=torch.float32, device=self.device)
            self.head.command[:, :4] = torch.tensor(self._head, dtype=torch.float32, device=self.device)
            self._apply_tether()
            act = self.policy(self.obs)
            self.obs, _, dones, extras = self.wrapped.step(act)
        self.t += DT
        self._k += 1
        self._sync_cpu()
        if self._robot_touches_tag():
            self._touched = True
        self._fell = bool(dones[0]) and not bool(extras.get("time_outs", torch.zeros(1))[0])
        if self._k % self.camera_period == 0:
            self._last_image = self._render()
            self._last_image_t = self.t

    # ---------------- sensors ----------------
    def _sync_cpu(self):
        d = self.env.sim.data
        self.mjd.qpos[:] = d.qpos[0].cpu().numpy()
        self.mjd.qvel[:] = d.qvel[0].cpu().numpy()
        self.mjd.mocap_pos[:] = d.mocap_pos[0].cpu().numpy()
        self.mjd.mocap_quat[:] = d.mocap_quat[0].cpu().numpy()
        mujoco.mj_forward(self.mjm, self.mjd)

    def _render(self) -> np.ndarray:
        self.renderer.update_scene(self.mjd, camera=self.cam_id)
        pin = self.renderer.render()
        img = cv2.remap(pin, self._map_x, self._map_y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
        noise = self.rng.normal(0, 3.0, img.shape)
        return np.clip(img.astype(np.float32) + noise, 0, 255).astype(np.uint8)

    def _tof(self) -> np.ndarray:
        p = self.mjd.site_xpos[self.tof_site].copy()
        R = self.mjd.site_xmat[self.tof_site].reshape(3, 3)
        dirs = (R @ self._tof_dirs_site.T).T
        out = np.full(64, np.inf)
        gid = np.zeros(1, np.int32)
        groups = np.array([1, 1, 0, 0, 0, 0], np.uint8)  # desk, tag face + board; not the robot (groups 2, 3)
        for i, dvec in enumerate(dirs):
            dist = mujoco.mj_ray(self.mjm, self.mjd, p, dvec, groups, 1, -1, gid)
            if 0 <= dist <= 4.0:
                out[i] = dist * (1 + self.rng.normal(0, 0.02)) + self.rng.normal(0, 0.005)
        return out.reshape(8, 8)

    def read(self) -> Sensors:
        q = self.robot.data.root_link_quat_w[0].cpu().numpy().astype(np.float64)
        yaw_err = self._yaw_offset + self._yaw_drift_rate * self.t
        qz = np.array([math.cos(yaw_err / 2), 0, 0, math.sin(yaw_err / 2)])
        imu_q = _quat_mul(qz, q)
        gyro = self.robot.data.root_link_ang_vel_b[0].cpu().numpy() + self.rng.normal(0, 0.005, 3)
        jp = self.robot.data.joint_pos[0].cpu().numpy().copy()
        img = self._last_image if self._last_image is not None and self._last_image_t >= self.t - 1e-9 else None
        return Sensors(self.t, img, self._last_image_t, self._tof(), imu_q, gyro, jp, self.joint_names)

    # ---------------- scoring only ----------------
    def _robot_touches_tag(self) -> bool:
        for g in self.tag_geoms:
            for r in self.robot_geoms:
                if mujoco.mj_geomDistance(self.mjm, self.mjd, r, g, 0.01, None) <= 0.0:
                    return True
        return False

    def truth(self) -> Truth:
        pos = self.robot.data.root_link_pos_w[0].cpu().numpy()
        q = self.robot.data.root_link_quat_w[0].cpu().numpy()
        yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
        v = self.robot.data.root_link_lin_vel_w[0].cpu().numpy()
        return Truth(self.t, pos, yaw, self.mjd.site_xpos[self.mouth_site].copy(),
                     float(np.linalg.norm(v[:2])),
                     getattr(self, "_fell", False) or 1-2*(q[1]**2+q[2]**2) < math.cos(math.pi/4), self._touched,
                     (float(self.mjd.xpos[self.tag_body, 0]), float(self.mjd.xpos[self.tag_body, 1]),
                      math.atan2(self.mjd.xmat[self.tag_body, 3], self.mjd.xmat[self.tag_body, 0])))

    def camera_pose_world(self):
        """Ground-truth camera pose (for checking perception only)."""
        return self.mjd.cam_xpos[self.cam_id].copy(), self.mjd.cam_xmat[self.cam_id].reshape(3, 3).copy()

    def render_pinhole(self) -> np.ndarray:
        self.renderer.update_scene(self.mjd, camera=self.cam_id)
        return self.renderer.render()


class SimPrimitives:
    """Task-card adapter. Only observe() sensors determine primitive completion."""
    def __init__(self, sim, params):
        from harness_observation import Grounding
        self.sim = sim
        self.grounding = Grounding(params)
        self.last = {"status": "idle"}
        self.head = [0., 0., 0., 0.]
        self.image = None
        self.image_t = -math.inf
        from harness_result import Stillness
        self.stillness = Stillness()
        self.previous_sample = None
        self.still_s = 0.
        from task_score import DeskScore
        self.score = DeskScore()

    def reset(self, layout):
        from task_score import DeskScore
        from harness_result import Stillness
        self.sim.reset(*layout["robot_pose"], tag_pose=layout["tag_pose"], seed=layout["seed"])
        self.last = {"status": "idle"}
        self.head = [0., 0., 0., 0.]
        self.score = DeskScore()
        self.score.update(self.sim.truth())
        self.stillness = Stillness()
        self.previous_sample = None
        self.still_s = 0.
        self.image = None
        self.image_t = -math.inf
        return self.observe()

    def now(self):
        return self.sim.t

    def observe(self):
        sensors = self.sim.read()
        if self.previous_sample is not None and sensors.t > self.previous_sample[0]:
            dt = sensors.t-self.previous_sample[0]
            velocity = (sensors.joint_pos-self.previous_sample[1])/dt
            self.still_s = self.stillness.update(sensors.t, velocity, sensors.imu_gyro)
        self.previous_sample = (sensors.t, sensors.joint_pos.copy())
        if sensors.image is not None:
            self.image, self.image_t = sensors.image, sensors.image_t
        w, x, y, z = sensors.imu_quat
        yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
        tilt = math.degrees(math.acos(np.clip(1-2*(x*x+y*y), -1, 1)))
        image = self.image if sensors.t-self.image_t <= .15 else None
        tag = self.grounding.tag(image, self.image_t, sensors.joint_pos, sensors.joint_names)
        valid = sensors.tof[np.isfinite(sensors.tof) & (sensors.tof > 0)]
        return dict(tag=tag, tof_m=float(np.median(valid)) if valid.size else None,
                    yaw_rad=yaw, tilt_deg=tilt, fell=tilt > 45, voltage=None, last=self.last, still_s=self.still_s,
                    stillness_source="encoder_gyro_proxy")

    def stop(self):
        self.sim.command(0, 0, 0, self.head)
        return {"status": "cancelled"}

    def execute(self, action, timeout=30):
        from harness_result import result as normalize
        self.last = normalize(**self._execute(action, timeout))
        return self.last

    def _execute(self, action, timeout=30):
        name, args = action["name"], action.get("args", {})
        if timeout <= 0:
            return {"status": "timeout"}
        before = self.observe()
        speed, turn = 0., 0.
        if name == "walk":
            speed = float(args["speed"])
            duration = float(args["duration"])
            if abs(speed) > .2 or not 0 < duration <= 30:
                return {"status": "rejected", "reason": "walk bounds"}
        elif name == "turn":
            angle = float(args["angle"])
            if not math.isfinite(angle):
                return {"status": "rejected"}
            duration = 2 + 4*abs(angle)
        elif name == "look":
            self.head[1:3] = [float(args["pitch"]), float(args["yaw"])]
            duration = .5
        elif name in ("home", "stand", "stop"):
            if name == "home":
                self.head = [0., 0., 0., 0.]
            duration = .5
        else:
            return {"status": "rejected", "reason": "primitive unsupported by sim adapter"}
        if not all(math.isfinite(v) for v in [speed, duration, *self.head]):
            return {"status": "rejected", "reason": "nonfinite args"}
        start = self.now()
        previous_yaw = before["yaw_rad"]
        traveled_yaw = 0.
        status = "success"
        obs = before
        try:
            while self.now()-start < min(duration, timeout):
                if name == "turn":
                    from turn_control import step as turn_step
                    turn, traveled_yaw, reason = turn_step(angle, self.now()-start,
                                                          obs["yaw_rad"], previous_yaw, traveled_yaw)
                    previous_yaw = obs["yaw_rad"]
                    if reason:
                        status = "success" if reason == "angle reached" else "timeout"
                        break
                self.sim.command(speed, 0, turn, self.head)
                self.sim.step()
                self.score.update(self.sim.truth())
                obs = self.observe()
                if name != "turn":
                    traveled_yaw += math.remainder(obs["yaw_rad"]-previous_yaw, math.tau)
                    previous_yaw = obs["yaw_rad"]
                if obs["fell"]:
                    status = "fell"
                    break
            else:
                if duration > timeout or name == "turn":
                    status = "timeout"
        finally:
            self.stop()
        if name == "turn":
            traveled_yaw += math.remainder(obs["yaw_rad"]-previous_yaw, math.tau)
        self.last = dict(status=status, delta_yaw_rad=traveled_yaw,
                         distance_estimate_m=speed*(self.now()-start),
                         tilt_deg=obs["tilt_deg"], fell=obs["fell"], voltage=None)
        return self.last
