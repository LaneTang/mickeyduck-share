"""Tag perception for the desk-ArUco task. Uses only robot-side data (image, joint encoders).

detect(image) -> TagObs in the camera frame (OpenCV: x right, y down, z forward)
CameraKinematics.cam_in_trunk(joint_pos) -> camera pose in the trunk frame via the MJCF
tag_in_trunk(...) -> tag centre + facing normal in the trunk frame (x fwd, y left, z up)
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import cv2
import mujoco
import numpy as np

SHARE = Path(__file__).resolve().parents[1]
MODEL_XML = SHARE / "model/mickeyduck/robot_walk.xml"

# OpenCV camera axes (x right, y down, z fwd) expressed in the fwd/left/up camera frame.
R_FLU_CV = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=np.float64)


@dataclass
class TagObs:
    t: float
    p_cam: np.ndarray        # tag centre, OpenCV camera frame (m)
    n_cam: np.ndarray        # tag normal pointing OUT of the tag face (toward the viewer), OpenCV frame
    corners: np.ndarray      # 4x2 px
    reproj_px: float


class TagDetector:
    def __init__(self, K, D, dictionary: str, marker_size: float, tag_id: int = 1, distance_bias: float = 0.0):
        """distance_bias (m): the real camera reads this much too far; it is taken off along the line of sight.
        0 in the sim. For the duck use real_distance_bias() (config/camera_aruco/aruco_config.yaml)."""
        self.K, self.D, self.size, self.tag_id, self.bias = K, D, marker_size, tag_id, float(distance_bias)
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary)), params)
        h = marker_size / 2
        # IPPE_SQUARE corner order: top-left, top-right, bottom-right, bottom-left (marker frame, z out of face).
        self.obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)

    def detect(self, image: np.ndarray, t: float) -> TagObs | None:
        gray = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
        corners, ids, _ = self.det.detectMarkers(gray)
        if ids is None:
            return None
        for c, i in zip(corners, ids.ravel()):
            if int(i) != self.tag_id:
                continue
            c = c.reshape(4, 2).astype(np.float64)
            ok, rvec, tvec = cv2.solvePnP(self.obj, c, self.K, self.D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                return None
            proj, _ = cv2.projectPoints(self.obj, rvec, tvec, self.K, self.D)
            err = float(np.linalg.norm(proj.reshape(4, 2) - c, axis=1).mean())
            R, _ = cv2.Rodrigues(rvec)
            p = tvec.ravel()
            if self.bias:
                p = p * max(0.0, 1.0 - self.bias / float(np.linalg.norm(p)))
            return TagObs(t, p, R[:, 2], c, err)
        return None


def real_distance_bias() -> float:
    """Distance bias of the duck's real camera (m), from config/camera_aruco/aruco_config.yaml."""
    import yaml

    return float(yaml.safe_load((SHARE / "config/camera_aruco/aruco_config.yaml").read_text()).get("real_distance_bias_m", 0.0))


class CameraKinematics:
    """Camera pose in the trunk frame from joint encoders, using our MJCF (same as on the robot)."""

    def __init__(self, xml: Path = MODEL_XML):
        from camera_mount import Q_FWD_CAM, _quat_mul  # same camera mounting as the sim (no torch)

        spec = mujoco.MjSpec.from_file(str(xml))
        site = next(s for s in spec.sites if s.name == "head_camera")
        cam = site.parent.add_camera(name="head_cam")
        cam.pos = list(site.pos)
        cam.quat = _quat_mul(site.quat, Q_FWD_CAM)
        self.m = spec.compile()
        self.d = mujoco.MjData(self.m)
        self.cam = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_CAMERA, "head_cam")
        self.trunk = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "trunk_base")
        self.qadr = {}
        for j in range(self.m.njnt):
            if self.m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE:
                self.qadr[mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_JOINT, j)] = self.m.jnt_qposadr[j]

    def cam_in_trunk(self, joint_pos: np.ndarray, joint_names: list[str]):
        self.d.qpos[:] = 0
        self.d.qpos[3] = 1.0  # free joint at identity
        for name, q in zip(joint_names, joint_pos):
            if name in self.qadr:
                self.d.qpos[self.qadr[name]] = q
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_camlight(self.m, self.d)  # camera poses are not set by mj_kinematics
        Rt = self.d.xmat[self.trunk].reshape(3, 3)
        pt = self.d.xpos[self.trunk]
        Rc = self.d.cam_xmat[self.cam].reshape(3, 3)  # MuJoCo camera frame (x right, y up, -z fwd)
        pc = self.d.cam_xpos[self.cam]
        R_trunk_mjcam = Rt.T @ Rc
        p_trunk_cam = Rt.T @ (pc - pt)
        # OpenCV frame = MuJoCo camera frame with y and z flipped.
        R_trunk_cv = R_trunk_mjcam @ np.diag([1.0, -1.0, -1.0])
        return R_trunk_cv, p_trunk_cam


def tag_in_trunk(obs: TagObs, R_trunk_cv: np.ndarray, p_trunk_cam: np.ndarray):
    """Tag centre and outward normal in the trunk frame (x fwd, y left, z up)."""
    p = R_trunk_cv @ obs.p_cam + p_trunk_cam
    n = R_trunk_cv @ obs.n_cam
    return p, n
