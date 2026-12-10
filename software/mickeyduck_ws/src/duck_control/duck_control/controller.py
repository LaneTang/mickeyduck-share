"""Last checks at the motor boundary, independent of console and action state."""

import math
import threading
import time

import numpy as np
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from duck_interfaces.msg import ServoRaw
from duck_core.safety import SafetyFilter, SafetyLimits

from .buses import NAMES, ServoBoards


class LocalController(Node):
    def __init__(self, cal, fake, home):
        super().__init__("local_controller")
        self.cal, self.home = cal, np.array(home)
        if np.any(self.home < cal.lower) or np.any(self.home > cal.upper):
            raise ValueError("training HOME is outside calibrated travel")
        self.stand_target = self.home.copy()
        self.lock = threading.RLock()
        self.armed = False
        self.fault = ""
        self.healthy = False
        self.last_target = self.last_feedback = -math.inf
        self.voltage = math.nan
        self.tilt_ticks = self.low_ticks = 0
        self.off_retry = 0.
        self.off_reason = ""
        self.console_session = None
        self.console_fallback = False
        self.last_step = -math.inf
        self.last_stamp_ns = -1
        self.last_clamp_log = -math.inf
        self.limits = SafetyLimits(cal.lower, cal.upper)
        self.raw_pub = self.create_publisher(ServoRaw, "/servo_raw", 1)
        self.create_subscription(JointState, "/joint_targets", self.target, 1)
        self.create_service(Trigger, "/estop", self.estop)
        self.create_timer(0.010, self.watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.boards = ServoBoards(cal, fake)

    def read(self):
        with self.lock:
            frame = self.boards.read()
            msg = ServoRaw(servo_id=self.cal.ids)
            msg.header.stamp = self.get_clock().now().to_msg()
            for i, sid in enumerate(self.cal.ids):
                if sid in frame:
                    count, volts, temp, flags = frame[sid]
                    msg.responding[i] = True
                    msg.position_counts[i], msg.voltage[i] = count, volts
                    msg.temperature[i], msg.error_flags[i] = float(temp), flags
            self.voltage = min((row[1] for row in frame.values()), default=math.nan)
            self.raw_pub.publish(msg)
            return msg

    def observe(self, raw, positions, gravity):
        with self.lock:
            now = time.monotonic()
            self.healthy = (all(raw.responding) and np.isfinite(positions).all()
                            and not any(raw.error_flags) and gravity is not None)
            self.positions = np.array(positions)
            if self.healthy:
                self.last_feedback = now
            elif self.armed:
                self._trip("SENSOR_FAULT")
                return
            tilted = gravity is not None and -gravity[2] < math.cos(math.pi / 4)
            self.tilt_ticks = self.tilt_ticks + 1 if tilted else 0
            low = math.isfinite(self.voltage) and self.voltage < self.limits.min_bus_voltage
            self.low_ticks = self.low_ticks + 1 if low else 0
            if self.armed and self.tilt_ticks >= 3:
                self._trip("FELL")
            if self.armed and self.low_ticks >= self.limits.max_low_voltage_ticks and not self.fault:
                self.fault = "LOW_VOLTAGE"

    def arm(self):
        with self.lock:
            if (self.fault or not self.healthy or self.tilt_ticks or self.low_ticks
                    or time.monotonic() - self.last_feedback > 0.06):
                return False
            if self.armed:
                return True
            if np.any(self.positions < self.cal.lower) or np.any(self.positions > self.cal.upper):
                return False
            self.commanded = self.positions.copy()
            self.filter = SafetyFilter(self.limits, self.positions, NAMES)
            self.armed = True  # Cleanup must release even if enabling is interrupted.
            try:
                self.boards.write(self.positions)  # Preload hold before enabling torque.
                self.boards.torque(True)
            except Exception:
                self._off("BUS_FAULT")
                raise
            self.last_target = time.monotonic()
            return True

    def watch_console(self, session):
        with self.lock:
            self.console_session = session
            self.console_fallback = False

    def console_expired(self, now):
        return self.console_session is not None and now >= self.console_session.expires_at

    def target(self, msg):
        self.apply_target(msg, standing=False)

    def apply_target(self, msg, standing, returning_to_stand=False):
        with self.lock:
            if not self.armed or self.fault:
                return
            now = time.monotonic()
            if now - self.last_target >= 0.20 or now - self.last_feedback > 0.10:
                self.watchdog()
                return
            stamp = msg.header.stamp
            stamp_ns = stamp.sec * 10**9 + stamp.nanosec
            age = self.get_clock().now().nanoseconds - stamp_ns
            if stamp_ns <= self.last_stamp_ns or not 0 <= age < 200_000_000:
                return
            if tuple(msg.name) != NAMES or len(msg.position) != len(NAMES) or not np.isfinite(msg.position).all():
                self.get_logger().warning("invalid joint target frame", throttle_duration_sec=1.)
                return
            self.last_stamp_ns = stamp_ns
            if self.console_expired(now) and not returning_to_stand:
                return
            self.last_target = now
            self._write(self.stand_target if self.console_fallback else np.asarray(msg.position), now)
            if standing:
                self.stand_target = self.commanded.copy()

    def _write(self, q, now):
        if np.any(q < self.cal.lower) or np.any(q > self.cal.upper):
            if now - self.last_clamp_log >= 1.0:
                self.get_logger().warning("joint target clamped to calibrated travel")
                self.last_clamp_log = now
        max_delta = self.limits.max_step * min(1., max(0., (now - self.last_step)/0.020))
        limited = self.commanded + np.clip(q - self.commanded, -max_delta, max_delta)
        safe = self.filter.filter(limited, np.ones(len(NAMES), dtype=bool))
        self.boards.write(safe)
        self.commanded = safe
        self.last_step = now

    def watchdog(self):
        with self.lock:
            now = time.monotonic()
            if self.fault == "TORQUE_OFF_UNCONFIRMED" and now >= self.off_retry:
                try:
                    self._off(self.off_reason)
                except RuntimeError as exc:
                    self.get_logger().error(str(exc), throttle_duration_sec=2.)
            if not self.armed:
                return
            if now - self.last_feedback > 0.10:
                self._trip("SENSOR_FAULT")
            elif self.fault == "LOW_VOLTAGE" or now - self.last_target >= 0.20:
                if not self.fault:
                    self.fault = "COMMAND_EXPIRED"
                if now - self.last_step >= 0.020:
                    self._write(self.stand_target, now)
            elif self.console_expired(now) and now - self.last_target >= 0.030:
                # Allow the normal 20 ms policy ramp. If inference stalls, the
                # independent safety timer starts slewing at the motor boundary.
                if not self.console_fallback or now - self.last_step >= 0.020:
                    self._write(self.stand_target, now)
                self.console_fallback = True

    def _trip(self, reason):
        try:
            self._off(reason)
        except RuntimeError as exc:
            self.get_logger().error(str(exc))

    def _off(self, reason):
        self.armed = False
        self.watch_console(None)
        self.off_reason = reason
        try:
            self.boards.torque(False)
            self.fault = self.off_reason
        except Exception:
            self.off_retry = time.monotonic() + 0.20
            self.fault = "TORQUE_OFF_UNCONFIRMED"
            raise

    def relax(self):
        with self.lock:
            self._off(self.off_reason if self.fault == "TORQUE_OFF_UNCONFIRMED" else self.fault)

    def estop(self, _, reply):
        with self.lock:
            try:
                self._off("ESTOP")
                reply.success, reply.message = True, "torque off confirmed"
            except Exception as exc:
                reply.success, reply.message = False, str(exc)
        return reply

    def shutdown_motors(self):
        with self.lock:
            if self.armed or self.fault == "TORQUE_OFF_UNCONFIRMED":
                self._off("SHUTDOWN")
                self.get_logger().info("shutdown: torque off confirmed")
            else:
                self.fault = "SHUTDOWN"

    def close(self):
        with self.lock:
            try:
                self.shutdown_motors()
            finally:
                self.boards.close()
