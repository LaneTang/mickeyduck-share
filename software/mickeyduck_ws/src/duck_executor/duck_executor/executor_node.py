"""Pi-side ROS action server for console policy motion. Hardware belongs to the controller."""

import json
import math
import time

import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String

from duck_interfaces.action import Primitive
from duck_interfaces.msg import RobotState
from .primitives.direct import relax
from .primitives.policy import stand, turn, walk
from .primitives.direct.trajectory import DirectMotion, KEYS
from .heartbeat import CHALLENGE_PERIOD, LEASE, ConsoleHeartbeat
from .policy_runtime import JOINTS, PolicyRuntime

PERIOD = 0.020
RAMP_SECONDS = 0.20
SETTLE_SECONDS = 0.20
SETTLE_TIMEOUT = 5.0


def arguments(request):
    args = json.loads(request.args_json)
    keys = {"walk": {"speed", "duration"}, "stand": set(), "turn": {"angle"}, **KEYS}
    if not isinstance(args, dict) or set(args) != keys.get(request.name):
        raise ValueError("unknown primitive or arguments")
    if request.name == "joint" and args["name"] not in JOINTS:
        raise ValueError("joint requires a policy joint name")
    if request.name == "nod" and (type(args["times"]) is not int or args["times"] < 1):
        raise ValueError("nod requires a positive integer count")
    if any(type(v) not in (int, float) or not math.isfinite(v) for k,v in args.items() if k != "name"):
        raise ValueError("arguments must be finite numbers")
    if request.name == "walk" and (abs(args["speed"]) > 0.2 or args["duration"] <= 0):
        raise ValueError("walk requires |speed| <= 0.2 m/s and positive duration")
    return args


class PrimitiveExecutor(Node):
    def __init__(self, controller=None, sensors=None):
        super().__init__("primitive_executor")
        self.controller, self.sensors = controller, sensors
        self.direct = None
        self.hold = None
        self.sample_stamps = {}
        self.policy = PolicyRuntime(self.declare_parameter("policy_path", "").value)
        self.heartbeat = ConsoleHeartbeat()
        self.samples = {}
        self.active = None
        self.driving = False
        self.mode = "IDLE"
        self.still_since = None
        self.twist = np.zeros(3)
        self.yaw = self.tilt = math.nan
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.challenge_pub = self.create_publisher(String, "/console/challenge", 1)
        self.ack_pub = self.create_publisher(String, "/console/heartbeat_ack", 10)
        self.targets_pub = self.create_publisher(JointState, "/joint_targets", 1)
        self.state_pub = self.create_publisher(RobotState, "/robot_state", 1)
        self.create_subscription(String, "/console/heartbeat", self.echo, 1)
        self.create_subscription(JointState, "/joint_states", self.joints, qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu", self.imu, qos_profile_sensor_data)
        self.server = ActionServer(self, Primitive, "/primitive", self.execute,
                                   cancel_callback=self.cancel,
                                   handle_accepted_callback=self.accepted,
                                   callback_group=ReentrantCallbackGroup())
        self.create_timer(CHALLENGE_PERIOD, self.challenge, clock=self.steady)
        if controller is None:
            self.create_timer(PERIOD, self.tick, clock=self.steady)
        self.create_timer(0.1, self.publish_state, clock=self.steady)

    def challenge(self):
        self.challenge_pub.publish(String(data=self.heartbeat.challenge(time.monotonic())))

    def echo(self, msg):
        session, sep, challenge = msg.data.partition("/")
        if sep and self.heartbeat.reply(session, challenge, time.monotonic()):
            self.ack_pub.publish(msg)

    def new_sample(self, name, stamp):
        ns = stamp.sec * 10**9 + stamp.nanosec
        if ns <= self.sample_stamps.get(name, -1) or not 0 <= self.get_clock().now().nanoseconds - ns < 60_000_000:
            return False
        self.sample_stamps[name] = ns
        return True

    def joints(self, msg):
        if not self.new_sample("joints", msg.header.stamp):
            return
        if (len(msg.name) == 15 and set(msg.name) == set(JOINTS) and
                len(msg.position) == len(msg.velocity) == 15 and
                np.isfinite(msg.position).all() and np.isfinite(msg.velocity).all()):
            self.samples["joints"] = time.monotonic(), msg
        else:
            self.samples.pop("joints", None)

    def imu(self, msg):
        if not self.new_sample("imu", msg.header.stamp):
            return
        q = msg.orientation
        gyro = msg.angular_velocity
        quat = np.array([q.x, q.y, q.z, q.w])
        rates = np.array([gyro.x, gyro.y, gyro.z])
        if (msg.orientation_covariance[0] < 0 or not np.isfinite(rates).all() or
                not 0.98 <= np.linalg.norm(quat) <= 1.02):
            self.samples.pop("imu", None)
            return
        x, y, z, w = quat / np.linalg.norm(quat)
        gravity = [2*(w*y-x*z), -2*(y*z+w*x), 2*(x*x+y*y)-1]
        self.yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
        self.tilt = math.acos(np.clip(-gravity[2], -1, 1))
        now = time.monotonic()
        prior = self.samples.get("imu")
        if self.mode == "SETTLING" and stand.settled(self.tilt, rates):
            if self.still_since is None or prior is None or now - prior[0] >= 0.060:
                self.still_since = now
        else:
            self.still_since = None
        self.samples["imu"] = now, (rates, gravity)

    def sensors_fresh(self, now):
        return len(self.samples) == 2 and all(now - t < 0.060 for t, _ in self.samples.values())

    def rejection_reason(self, request):
        try:
            args = arguments(request)
            if request.name in KEYS:
                if self.controller is None:
                    raise ValueError("local controller required")
                if request.name != "relax":
                    if self.mode not in ("STAND", "READY", "RELAXED"):
                        raise ValueError("standing state required")
                    self.new_direct(request.name, args)
        except (ValueError, TypeError, OverflowError) as e:
            return str(e)
        now = time.monotonic()
        if self.active:
            return "another primitive is active"
        if request.name != "relax" and self.mode in ("RAMP_DOWN", "SETTLING"):
            return "waiting for the body to settle"
        if (request.name != "relax" and (not self.sensors_fresh(now) or
                (self.controller and (self.controller.fault or self.mode in ("IDLE", "STARTING"))))):
            return self.controller.fault if self.controller and self.controller.fault else "fresh joint and IMU readings and ready controller required"
        if not self.heartbeat.fresh(request.console_session, request.challenge, now):
            return "console session expired; send a new goal after the heartbeat returns"
        return ""

    def accepted(self, handle):
        now = time.monotonic()
        request = handle.request
        reason = self.rejection_reason(request)
        if reason or not self.heartbeat.bind(request.console_session, request.challenge, now):
            self.reject(handle, reason or "console session expired")
            return
        self.active = handle
        self.done = Future()
        self.args = arguments(request)
        self.last_feedback = -math.inf
        self.start = now
        self.stop_time = None
        self.stop_reason = ""
        self.turn_travel = 0.
        self.last_yaw = self.yaw
        self.hold = None
        self.direct = None
        if request.name == "relax":
            handle.execute(self.relax)
            return
        if not self.driving and not self.begin_stand(now):
            self.active = None
            self.heartbeat.release()
            self.reject(handle, "cannot arm: verify level, feedback, voltage and travel")
            return
        if request.name in KEYS:
            self.direct = self.new_direct(request.name, self.args)
        self.settled_since = None
        self.mode = "RUNNING"
        if self.controller:
            self.controller.watch_console(self.heartbeat.sessions[self.heartbeat.owner])
        handle.execute()

    def pose(self):
        joints = self.samples["joints"][1]
        order = [joints.name.index(name) for name in JOINTS]
        return np.asarray(joints.position)[order], np.asarray(joints.velocity)[order]

    def new_direct(self, name, args):
        if "joints" not in self.samples:
            raise ValueError("missing joint feedback")
        return DirectMotion(name, args, self.pose()[0], self.controller.cal.lower, self.controller.cal.upper)

    def begin_stand(self, now):
        if self.controller and (self.tilt > math.radians(10) or not self.controller.arm()):
            return False
        self.policy.reset()
        self.blend_start = now
        self.initial = self.pose()[0]
        self.driving = True
        self.twist.fill(0)
        self.mode = "STARTING"
        return True

    def relax(self, handle):
        try:
            detail = relax.release(self.controller)
            self.mode = "RELAXED"
            status = "success"
            handle.succeed()
        except Exception as exc:
            status, detail = "rejected", str(exc)
            self.mode = "TORQUE_OFF_UNCONFIRMED"
            handle.abort()
        self.driving = False
        self.active = None
        self.heartbeat.release()
        return Primitive.Result(status=status, summary_json=json.dumps({"mode": self.mode, "reason": detail}))

    def reject(self, handle, reason):
        # ROS goal admission has no diagnostic field. Finish the handle without
        # touching the active primitive, so the caller receives a structured reason.
        def result(rejected):
            rejected.abort()
            return Primitive.Result(status="rejected", summary_json=json.dumps({"reason": reason}))
        self.get_logger().warning(f"Goal rejected: {reason}")
        handle.execute(result)

    async def execute(self, handle):
        # Single-threaded executor: control, sensor and action callbacks cannot race.
        return await self.done

    def cancel(self, handle):
        return CancelResponse.ACCEPT if handle == self.active else CancelResponse.REJECT

    def finish(self, status, reason):
        handle = self.active
        if handle.is_cancel_requested:
            handle.canceled()
        elif status == "success":
            handle.succeed()
        else:
            handle.abort()
        summary = {"reason": reason, "mode": self.mode, "yaw": self.yaw,
                   "delta_yaw": self.turn_travel, "tilt": self.tilt}
        if self.controller and math.isfinite(self.controller.voltage):
            summary["battery_voltage"] = self.controller.voltage
        if self.controller and not self.hold:
            self.controller.watch_console(None)
        self.done.set_result(Primitive.Result(status=status, summary_json=json.dumps(summary)))
        self.active = None
        self.heartbeat.release()

    def stop(self, now, reason):
        interruption = reason in ("cancel requested", "console heartbeat expired")
        if self.stop_time is None or (interruption and self.stop_reason == "joint target settled"):
            self.stop_time, self.stop_reason = now, reason
            self.before_stop = self.twist.copy()
            self.mode = "RAMP_DOWN"
            self.still_since = None
        elif interruption:
            # Keep an existing deceleration ramp and record the interruption.
            self.stop_reason = reason

    def command(self, now):
        name = self.active.request.name
        if not self.heartbeat.check(now):
            self.stop(now, "console heartbeat expired")
        elif self.active.is_cancel_requested:
            self.stop(now, "cancel requested")
        elif self.direct is not None:
            elapsed = now - self.start
            if elapsed >= self.direct.duration:
                if self.direct.settled(*self.pose()):
                    if self.settled_since is None:
                        self.settled_since = now
                    elif now - self.settled_since >= 0.12:
                        self.stop(now, "joint target settled")
                else:
                    self.settled_since = None
                if elapsed > self.direct.duration + 3.0:
                    self.stop(now, "joint timeout")
        elif self.stop_time is None:
            elapsed = now - self.start
            reason = ""
            if name == "walk":
                speed, reason = walk.step(self.args["speed"], self.args["duration"], elapsed)
                if not reason:
                    self.twist[0] = speed
            elif name == "turn":
                rate, self.turn_travel, reason = turn.step(self.args["angle"], elapsed, self.yaw,
                                                           self.last_yaw, self.turn_travel)
                self.last_yaw = self.yaw
                if not reason:
                    self.twist[2] = rate
            elif elapsed >= 1 and stand.settled(self.tilt, self.samples["imu"][1][0]):
                reason = "stand"
            elif elapsed >= 5:
                reason = "stand timeout"
            if reason:
                self.stop(now, reason)
        if self.stop_time is not None:
            # Apply the first reduction on the expiry tick itself.
            fraction = max(0., 1 - (now - self.stop_time + PERIOD) / RAMP_SECONDS)
            self.twist[:] = self.before_stop * fraction
            if fraction == 0:
                self.mode = "SETTLING"

    def tick(self):
        now = time.monotonic()
        if self.controller and self.controller.fault:
            self.mode = self.controller.fault
            self.driving = False
            self.twist.fill(0)
            if self.active and self.active.request.name != "relax":
                self.finish("fell" if self.mode == "FELL" else "rejected", self.mode)
            return
        if not self.driving:
            if (self.controller and self.mode == "IDLE" and self.sensors_fresh(now)
                    and np.max(np.abs(self.pose()[1])) < 0.15):
                self.begin_stand(now)
            return
        if (self.mode == "STARTING" and self.sensors_fresh(now) and now - self.blend_start >= 1
                and stand.settled(self.tilt, self.samples["imu"][1][0])):
            self.mode = "READY"
        if not self.sensors_fresh(now):
            self.mode = "SENSOR_FAULT"
            self.driving = False
            self.twist.fill(0)
            if self.active:
                self.finish("rejected", "stale sensor input")
            return
        if self.active and self.active.request.name == "relax":
            return
        if self.active:
            self.command(now)
        joints = self.samples["joints"][1]
        gyro, gravity = self.samples["imu"][1]
        decision_stamp = self.get_clock().now().to_msg()
        target = self.policy.targets(gyro, gravity, joints.name, joints.position, joints.velocity,
                                     self.twist, [0.]*4, [0.]*6, 0.)
        if self.direct:
            direct_target = self.direct.target(target, now - self.start)
            if self.stop_time is not None and self.stop_reason != "joint target settled":
                # Freeze the direct trajectory at interruption and blend back to standing.
                direct_target = self.direct.target(target, self.stop_time - self.start)
                mix = min(1., (now - self.stop_time + PERIOD) / RAMP_SECONDS)
                direct_target += mix * (target - direct_target)
            target = direct_target
        elif self.hold:
            held = self.hold.target(target, self.hold.duration)
            if self.hold_release is None and now - self.hold_session.last >= LEASE:
                self.hold_release = now
                self.mode = "RAMP_DOWN"
            if self.hold_release is None:
                target = held
            else:
                mix = min(1., (now - self.hold_release + PERIOD) / RAMP_SECONDS)
                target = held + mix * (target - held)
                if mix >= 1.:
                    self.mode, self.hold = "SETTLING", None
                    self.still_since = None
                    self.controller.watch_console(None)
        blend = min(1., now - self.blend_start)
        target = self.initial + blend * (target - self.initial)
        msg = JointState(name=list(JOINTS), position=target.tolist())
        msg.header.stamp = decision_stamp
        if self.controller:
            standing = self.mode in ("READY", "STAND") and not self.hold and not self.active
            returning = (self.mode in ("RAMP_DOWN", "SETTLING")
                         and (self.hold is not None or self.stop_reason != "joint target settled"))
            self.controller.apply_target(msg, standing, returning_to_stand=returning)
        self.targets_pub.publish(msg)
        if self.active:
            self.publish_feedback(now)
        if self.active and self.stop_time == now and self.stop_reason == "console heartbeat expired":
            sent = self.heartbeat.sessions[self.heartbeat.owner].last
            age_ms = (time.monotonic() - sent) * 1000
            self.get_logger().info(f"Heartbeat expired: first ramp target published {age_ms:.2f} ms "
                                   f"after last echoed challenge issuance; twist={self.twist.tolist()}")
        if self.mode == "SETTLING":
            self.check_settled(now)

    def check_settled(self, now):
        last_imu = self.samples["imu"][0]
        if self.still_since is None or last_imu - self.still_since < SETTLE_SECONDS:
            if self.active and now - self.stop_time >= RAMP_SECONDS + SETTLE_TIMEOUT:
                self.direct = None
                self.finish("timeout", f"{self.stop_reason}: body did not settle")
            return

        self.mode = "STAND"
        if self.active:
            status = {"console heartbeat expired": "cancelled", "cancel requested": "cancelled",
                      "turn timeout": "timeout", "joint timeout": "timeout", "stand timeout": "timeout"}.get(self.stop_reason, "success")
            self.hold = self.direct if status == "success" else None
            if self.hold:
                # Expiry creates a new Session object. A reconnect cannot revive this hold.
                self.hold_session = self.heartbeat.sessions[self.heartbeat.owner]
                self.hold_release = None
            self.direct = None
            self.finish(status, self.stop_reason)

    def publish_feedback(self, now):
        if now - self.last_feedback < 0.10:
            return
        name = self.active.request.name
        if self.direct:
            progress = (now-self.start)/self.direct.duration
        elif name == "walk":
            progress = (now - self.start) / self.args["duration"]
        elif name == "turn":
            angle = self.args["angle"]
            progress = self.turn_travel / angle if angle else 1.
        else:
            progress = now - self.start
        self.active.publish_feedback(Primitive.Feedback(progress=float(np.clip(progress, 0., 1.))))
        self.last_feedback = now

    def publish_state(self):
        msg = RobotState(mode=self.mode, active_primitive=self.active.request.name if self.active else "",
                         yaw=self.yaw, tilt=self.tilt, battery_voltage=math.nan,
                         fallen=bool(self.tilt > math.pi / 4))
        if self.controller:
            msg.battery_voltage = self.controller.voltage
            msg.fallen = self.controller.fault == "FELL"
            msg.sensor_names, msg.sensor_health, msg.sensor_rate_hz = self.sensors.health()
        msg.header.stamp = self.get_clock().now().to_msg()
        self.state_pub.publish(msg)


def main():
    rclpy.init()
    node = PrimitiveExecutor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
