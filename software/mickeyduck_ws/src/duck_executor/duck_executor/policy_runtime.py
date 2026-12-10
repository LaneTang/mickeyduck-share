"""Trial 1 mouth-v1 policy contract. All sensor inputs are in the training body frame."""

import numpy as np

# infer_policy.py at 29fe1f1. HOME uses the training pose, in radians.
HOME_BY_NAME = {
    "left_hip_yaw": 0.0, "left_hip_roll": -0.0873, "left_hip_pitch": -0.4579,
    "left_knee": -0.0049, "left_ankle": 0.4530,
    "neck_pitch": 0.3491, "head_pitch": 0.3491, "head_yaw": 0.0, "head_roll": 0.0,
    "mouth": 0.0,
    "right_hip_yaw": 0.0, "right_hip_roll": 0.0873, "right_hip_pitch": 0.4579,
    "right_knee": 0.0049, "right_ankle": -0.4530,
}
JOINTS = tuple(HOME_BY_NAME)
HOME = np.array(list(HOME_BY_NAME.values()), dtype=np.float32)
HOME.setflags(write=False)
OBSERVATIONS = ("base_ang_vel", "projected_gravity", "joint_pos", "joint_vel",
                "actions", "command", "head_command", "body_command", "mouth_command")
COMMANDS = ("twist", "head_pose", "body_pose", "mouth")


def vector(values, length, name):
    values = np.asarray(values, dtype=np.float32)
    if values.shape != (length,) or not np.isfinite(values).all():
        raise ValueError(f"{name} must contain {length} finite values")
    return values


def observation(gyro, gravity, names, position, velocity, previous, twist, head, body, mouth):
    names = tuple(names)
    if len(names) != len(JOINTS) or set(names) != set(JOINTS):
        raise ValueError("joint state must name each policy joint exactly once")
    order = [names.index(joint) for joint in JOINTS]
    return np.concatenate((
        vector(gyro, 3, "gyro"), vector(gravity, 3, "gravity"),
        vector(position, 15, "position")[order] - HOME,
        vector(velocity, 15, "velocity")[order], vector(previous, 15, "previous action"),
        vector(twist, 3, "twist"), vector(head, 4, "head"), vector(body, 6, "body"),
        vector([mouth], 1, "mouth"),
    ))


def check_metadata(metadata):
    for key, expected in (("joint_names", JOINTS), ("observation_names", OBSERVATIONS),
                          ("command_names", COMMANDS)):
        if key in metadata and tuple(metadata[key].split(",")) != expected:
            raise ValueError(f"incompatible {key}: {metadata[key]}")
    if "action_scale" in metadata and float(metadata["action_scale"]) != 1.0:
        raise ValueError("mouth-v1 requires action_scale 1.0")
    if "default_joint_pos" in metadata:
        defaults = vector(metadata["default_joint_pos"].split(","), 15, "default_joint_pos")
        # The exporter formats defaults to three decimal places.
        if not np.allclose(HOME, defaults, rtol=0, atol=0.00051):
            raise ValueError("model default_joint_pos differs from training HOME")


class PolicyRuntime:
    """Own one policy session and its unscaled previous action."""

    def __init__(self, path):
        # The Pi image supplies duck_core and ONNX Runtime. Use its CPU thread settings.
        from duck_core.adapters.onnx_policy import OnnxPolicy

        self.model = OnnxPolicy(path)
        if (self.model.obs_size, self.model.action_size) != (65, 15):
            raise ValueError("expected a 65-input, 15-output mouth-v1 policy")
        # The existing Pi adapter exposes sizes and inference, but no public metadata API.
        metadata = self.model._session.get_modelmeta().custom_metadata_map
        check_metadata(metadata)
        self.gait_period = float(metadata["gait_period"]) if "gait_period" in metadata else None
        self.previous = np.zeros(15, dtype=np.float32)

    def reset(self):
        self.previous.fill(0.0)

    def targets(self, gyro, gravity, names, position, velocity, twist, head, body, mouth):
        obs = observation(gyro, gravity, names, position, velocity, self.previous,
                          twist, head, body, mouth)
        action = vector(self.model.act(obs), 15, "policy action")
        self.previous[:] = action
        return HOME + action
