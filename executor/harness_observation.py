"""Task-relative grounding from images and joint encoders only."""
import math
from pathlib import Path

import numpy as np
import yaml

from perception import CameraKinematics, TagDetector, tag_in_trunk, real_distance_bias

SHARE = Path(__file__).resolve().parents[1]


class Grounding:
    def __init__(self, params, real=False):
        camera = yaml.safe_load((SHARE / "config/camera_aruco/camera_intrinsics.yaml").read_text())
        config = yaml.safe_load((SHARE / "config/camera_aruco/aruco_config.yaml").read_text())
        self.detector = TagDetector(np.array(camera["camera_matrix"]["data"]).reshape(3, 3),
                                    np.array(camera["distortion_coefficients"]["data"]),
                                    config["dictionary"], config["marker_size"],
                                    params.get("target_id", 1), real_distance_bias() if real else 0)
        self.kin = CameraKinematics()
        self.standoff = params.get("standoff_m", .2)

    def tag(self, image, timestamp, positions, names):
        result = {"seen": False, "fresh": False}
        if image is None:
            return result
        detected = self.detector.detect(image, timestamp)
        if detected is None:
            return result
        rotation, translation = self.kin.cam_in_trunk(positions, names)
        point, normal = tag_in_trunk(detected, rotation, translation)
        if not np.all(np.isfinite(point)) or detected.reproj_px > 3:
            return result
        # The tag's outward normal points toward the approach side.
        planar = normal[:2]
        length = float(np.linalg.norm(planar))
        if length < .5:
            return result
        planar = planar / length
        heading = math.atan2(-planar[1], -planar[0])
        import mujoco
        mouth_id = mujoco.mj_name2id(self.kin.m, mujoco.mjtObj.mjOBJ_SITE, "mouth_tip")
        if mouth_id < 0:
            raise RuntimeError("model has no mouth_tip")
        trunk_rotation = self.kin.d.xmat[self.kin.trunk].reshape(3, 3)
        mouth = trunk_rotation.T @ (self.kin.d.site_xpos[mouth_id] - self.kin.d.xpos[self.kin.trunk])
        desired_rotation = np.array([[math.cos(heading), -math.sin(heading)],
                                     [math.sin(heading), math.cos(heading)]])
        waypoint = point[:2] + planar * self.standoff - desired_rotation @ mouth[:2]
        plane_distance = float(np.dot(mouth-point, normal))
        tangent = np.array([-planar[1], planar[0]])
        return dict(seen=True, fresh=True, range_m=float(np.linalg.norm(point)), bearing_rad=math.atan2(point[1], point[0]),
                    normal_yaw_rad=heading, goal_x_m=float(waypoint[0]), goal_y_m=float(waypoint[1]),
                    plane_dist_m=plane_distance, lateral_m=float(np.dot(-point[:2], tangent)),
                    reproj_px=detected.reproj_px, image_t=timestamp)
