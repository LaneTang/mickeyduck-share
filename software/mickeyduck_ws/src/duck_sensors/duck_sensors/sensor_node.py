"""Sole owner of the IMU and perception devices; converts controller feedback to SI units."""

from collections import deque
from contextlib import ExitStack
import math
import threading
import time

import numpy as np
import yaml
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from duck_interfaces.msg import ServoRaw
from duck_core.adapters.fake_imu import FakeImu
from .perception import Perception


def rotation(q):
    v = np.asarray(q, dtype=float)
    if v.shape != (4,) or not np.isfinite(v).all() or abs(np.linalg.norm(v)-1) > 0.001:
        raise ValueError("configure the measured body_from_imu_quaternion_xyzw before hardware use")
    x, y, z, w = v / np.linalg.norm(v)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


class SensorNode(Node):
    def __init__(self, config, cal, names, fake):
        super().__init__("sensor_node")
        self.names, self.cal = list(names), cal
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 1)
        self.imu_pub = self.create_publisher(Imu, "/imu", 1)
        self.last_raw_ns = -1
        self.create_subscription(ServoRaw, "/servo_raw", self.raw_feedback, 1)
        self.previous, self.last_joint = None, 0.
        self.last_imu, self.yaw = 0., 0.
        self.lock = threading.Lock()
        self.times = {s: deque(maxlen=100) for s in ("joints", "imu", "camera", "tof")}
        self.valid = dict.fromkeys(self.times, -math.inf)
        with ExitStack() as stack:
            if fake:
                self.device = FakeImu()
            else:
                from duck_core.adapters.bno08x import Bno08xImu, GpioInt, LinuxI2cRaw

                c = yaml.safe_load((config / "imu.yaml").read_text())
                mount = rotation(c["body_from_imu_quaternion_xyzw"])
                pin = GpioInt(c["interrupt_line"])
                stack.callback(pin.close)
                bus = int(c["device"].rsplit("-", 1)[1])
                self.device = Bno08xImu(LinuxI2cRaw(bus, c["address"]), mount=mount, data_ready=pin)
                stack.callback(self.device.close)
                self.device.start()
                self.device.start_background()
            camera = yaml.safe_load((config / "camera.yaml").read_text())
            self.perception = Perception(self, camera, fake)
            stack.callback(self.perception.close)
            self.resources = stack.pop_all()

    def seen(self, sensor, valid=True):
        now = time.monotonic()
        with self.lock:
            self.times[sensor].append(now)
            if valid:
                self.valid[sensor] = now

    def health(self):
        now = time.monotonic()
        with self.lock:
            health, rates = [], []
            for name, samples in self.times.items():
                age = now - samples[-1] if samples else math.inf
                stale = 0.06 if name in ("imu", "joints") else 0.4
                status = "down" if now - self.valid[name] > 2 else "stale" if age > stale else "ok"
                health.append(status)
                rate = (len(samples)-1)/(samples[-1]-samples[0]) if len(samples)>1 and age < 1 else 0.
                rates.append(rate)
            return list(self.times), health, rates

    def raw_feedback(self, raw):
        stamp = raw.header.stamp
        stamp_ns = stamp.sec * 10**9 + stamp.nanosec
        if (stamp_ns > self.last_raw_ns and list(raw.servo_id) == self.cal.ids and
                0 <= self.get_clock().now().nanoseconds - stamp_ns < 60_000_000):
            self.joint_state(raw, time.monotonic())

    def joint_state(self, raw, now):
        self.last_raw_ns = raw.header.stamp.sec * 10**9 + raw.header.stamp.nanosec
        q = np.array([axis.to_radians(count) if ok else math.nan for axis, count, ok in
                      zip(self.cal.axes, raw.position_counts, raw.responding, strict=True)])
        velocity = np.full(len(q), np.nan)
        dt = now - self.last_joint
        if self.previous is not None and 0 < dt < 0.1:
            velocity = ((q - self.previous + math.pi) % math.tau - math.pi) / dt
        self.previous, self.last_joint = q, now
        msg = JointState(header=raw.header, name=self.names, position=q.tolist(), velocity=velocity.tolist())
        self.joint_pub.publish(msg)
        if np.isfinite(q).all() and np.isfinite(velocity).all():
            self.seen("joints")
        return msg

    def imu_state(self, now):
        reading = self.device.read()
        if not reading.fresh or not np.isfinite(reading.gyro).all() or not np.isfinite(reading.gravity).all():
            return None, None
        gravity = reading.gravity
        roll = math.atan2(-gravity[1], -gravity[2])
        pitch = math.asin(np.clip(gravity[0], -1., 1.))
        dt = now - self.last_imu
        if 0 < dt < 0.060 and abs(math.cos(pitch)) > 0.1:
            # Relative heading for turn(): gravity fixes roll/pitch; yaw integrates body gyro.
            rate = (reading.gyro[1]*math.sin(roll) + reading.gyro[2]*math.cos(roll))/math.cos(pitch)
            self.yaw = math.remainder(self.yaw + rate*dt, math.tau)
        self.last_imu = now
        sr, sp, sy = np.sin(np.array([roll, pitch, self.yaw])/2)
        cr, cp, cy = np.cos(np.array([roll, pitch, self.yaw])/2)
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        q = msg.orientation
        q.x, q.y, q.z, q.w = sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = map(float, reading.gyro)
        msg.linear_acceleration_covariance[0] = -1.
        self.imu_pub.publish(msg)
        self.seen("imu")
        return msg, gravity

    def close(self):
        self.resources.close()
