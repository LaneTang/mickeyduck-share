import math
import numpy as np


def settled(tilt, gyro):
    return tilt < math.radians(10) and np.linalg.norm(gyro) < 0.20
