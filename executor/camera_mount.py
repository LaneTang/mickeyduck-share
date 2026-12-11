"""Camera mounting shared by the sim and the real robot. Needs only numpy + mujoco (no torch), so it runs on the Pi."""
import mujoco
import numpy as np


def _mat2quat(R: np.ndarray) -> np.ndarray:
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.ascontiguousarray(R, dtype=np.float64).reshape(9))
    return q


def _quat_mul(a, b):
    out = np.zeros(4)
    mujoco.mju_mulQuat(out, np.asarray(a, float), np.asarray(b, float))
    return out


# Camera frame (MuJoCo: looks along -z, y up) expressed in a forward(x)/left(y)/up(z) frame.
R_FWD_CAM = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]], dtype=np.float64)
Q_FWD_CAM = _mat2quat(R_FWD_CAM)
