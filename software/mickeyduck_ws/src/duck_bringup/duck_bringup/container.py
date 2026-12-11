"""The three fast nodes share one process and their typed ROS messages in memory."""

from contextlib import ExitStack
import fcntl
import os
from pathlib import Path
import signal
import threading
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor

from duck_control.buses import Calibration, NAMES
from duck_control.controller import LocalController
from duck_executor.executor_node import PrimitiveExecutor, PERIOD
from duck_executor.policy_runtime import HOME
from duck_sensors.sensor_node import SensorNode


class FastPath:
    def __init__(self, controller, sensors, executor):
        self.control, self.sensors, self.executor = controller, sensors, executor
        self.frames, self.missed, self.worst = 0, 0, 0.
        self.previous_release = None
        self.lock = threading.Lock()
        self.pending = None
        self.wake = executor.create_guard_condition(self.infer)

    def frame(self):
        period_ns = round(PERIOD * 1e9)
        release = self.executor.steady.now().nanoseconds + self.timer.time_until_next_call() - period_ns
        raw = self.control.read()
        now = time.monotonic()
        joints = self.sensors.joint_state(raw, now)
        imu, gravity = self.sensors.imu_state(now)
        self.control.observe(raw, joints.position, gravity)
        # Keep acquisition, e-stop and watchdog live even if inference stalls.
        # Only the newest frame is useful to the policy. Count overwritten frames.
        with self.lock:
            if self.previous_release is not None:
                self.missed += max(0, round((release-self.previous_release)/period_ns)-1)
            self.previous_release = release
            if self.pending is not None:
                self.missed += 1
            self.pending = release, joints, imu
        self.wake.trigger()

    def infer(self):
        with self.lock:
            frame, self.pending = self.pending, None
        if frame is None:
            return
        release, joints, imu = frame
        self.executor.joints(joints)
        if imu is None:
            self.executor.samples.pop("imu", None)
        else:
            self.executor.imu(imu)
        self.executor.tick()
        latency = (self.executor.steady.now().nanoseconds - release) / 1e6
        with self.lock:
            self.missed += int(latency > PERIOD*1000)
            self.frames += 1
            self.worst = max(self.worst, latency)
        if self.frames % 500 == 0:
            self.report()

    def report(self):
        self.executor.get_logger().info(f"50 Hz fast path: {self.frames} frames, {self.missed} missed "
                                        f"deadlines, worst release-to-write {self.worst:.2f} ms")


def main():
    stopping = threading.Event()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    # Keep the ROS context alive until the motor thread has released torque.
    def request_stop(signum, frame):
        stopping.set()

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, request_stop)
    try:
        with ExitStack() as stack:
            config = Path(get_package_share_directory("duck_bringup")) / "config"
            fake = os.environ["DUCK_DEVICE_MODE"] == "fake"
            if os.environ["DUCK_DEVICE_MODE"] not in ("fake", "hardware"):
                raise ValueError("unknown device mode")
            if not fake:
                # The dashboard's own flock is held for the whole live session.
                lock = stack.enter_context(open("/servo_dash/.run.lock", "rb"))
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            cal = Calibration(config, fake)
            sensors = SensorNode(config, cal, NAMES, fake)
            stack.callback(sensors.destroy_node)
            stack.callback(sensors.close)
            control = LocalController(cal, fake, HOME)
            stack.callback(control.destroy_node)
            stack.callback(control.close)
            if not fake:
                policy = yaml.safe_load((config / "policy.yaml").read_text())
                modes = control.boards.position_modes()
                saved = control.boards.gains(saved=True)
                gains = control.boards.gains()
                control.get_logger().info(f"HD-1910M by servo: mode[33]={modes}, EEPROM[21]={saved}, active[50]={gains}")
                expected = policy["verified_position_p_register"]
                if expected is None or any(value != expected for value in gains.values()):
                    raise ValueError("verify the measured firmware gain against the training model before arming")
            executor = PrimitiveExecutor(control, sensors)
            stack.callback(executor.destroy_node)
            fast = FastPath(control, sensors, executor)
            fast.timer = control.create_timer(PERIOD, fast.frame, clock=executor.steady)
            # /estop and target expiry stay responsive during a slow inference.
            safety = SingleThreadedExecutor()
            safety.add_node(control)
            main_loop = SingleThreadedExecutor()
            safety.add_node(sensors)
            main_loop.add_node(executor)
            safety_errors = []

            def spin_safety():
                try:
                    while not stopping.is_set() and rclpy.ok():
                        safety.spin_once(timeout_sec=0.020)
                except ExternalShutdownException:
                    pass
                except Exception as exc:
                    safety_errors.append(exc)
                finally:
                    try:
                        control.shutdown_motors()
                    except Exception as exc:
                        safety_errors.append(exc)
                    stopping.set()
                    if rclpy.ok():
                        main_loop.wake()

            thread = threading.Thread(target=spin_safety, name="motor-safety", daemon=True)
            thread.start()
            try:
                while not stopping.is_set() and rclpy.ok():
                    main_loop.spin_once(timeout_sec=0.05)
            finally:
                stopping.set()
                thread.join()
                safety.shutdown()
                main_loop.shutdown()
                if rclpy.ok():
                    fast.report()
            if safety_errors:
                raise RuntimeError("motor safety executor stopped") from safety_errors[0]
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
