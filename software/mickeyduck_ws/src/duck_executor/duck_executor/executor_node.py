"""Pi-side ROS action server for console policy motion. Hardware belongs to the controller."""

import json
import math
import time

import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String

from duck_interfaces.action import Primitive
from duck_interfaces.msg import RobotState
from .heartbeat import CHALLENGE_PERIOD, ConsoleHeartbeat
from .policy_runtime import JOINTS, PolicyRuntime

PERIOD = 0.020
RAMP_SECONDS = 0.20
SETTLE_SECONDS = 0.20


def arguments(request):
    args = json.loads(request.args_json)
    keys = {"walk": {"speed", "duration"}, "stand": set(), "turn": {"angle"}}
    if not isinstance(args, dict) or set(args) != keys.get(request.name):
        raise ValueError("unknown primitive or arguments")
    if any(type(v) not in (int, float) or not math.isfinite(v) for v in args.values()):
        raise ValueError("arguments must be finite numbers")
    if request.name == "walk" and (abs(args["speed"]) > 0.2 or args["duration"] <= 0):
        raise ValueError("walk requires |speed| <= 0.2 m/s and positive duration")
    return args


class PrimitiveExecutor(Node):
    def __init__(self):
        super().__init__("primitive_executor")
        self.policy = PolicyRuntime(self.declare_parameter("policy_path", "").value)
        self.heartbeat = ConsoleHeartbeat()
        self.samples = {}
        self.active = None
        self.driving = False
        self.mode = "IDLE"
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
                                   goal_callback=self.goal, cancel_callback=self.cancel,
                                   handle_accepted_callback=self.accepted,
                                   callback_group=ReentrantCallbackGroup())
        self.create_timer(CHALLENGE_PERIOD, self.challenge, clock=self.steady)
        self.create_timer(PERIOD, self.tick, clock=self.steady)
        self.create_timer(0.1, self.publish_state, clock=self.steady)

    def challenge(self):
        self.challenge_pub.publish(String(data=self.heartbeat.challenge(time.monotonic())))

    def echo(self, msg):
        session, sep, challenge = msg.data.partition("/")
        if sep and self.heartbeat.reply(session, challenge, time.monotonic()):
            self.ack_pub.publish(msg)

    def joints(self, msg):
        if (len(msg.name) == 15 and set(msg.name) == set(JOINTS) and
                len(msg.position) == len(msg.velocity) == 15 and
                np.isfinite(msg.position).all() and np.isfinite(msg.velocity).all()):
            self.samples["joints"] = time.monotonic(), msg
        else:
            self.samples.pop("joints", None)

    def imu(self, msg):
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
        self.samples["imu"] = time.monotonic(), (rates, gravity)

    def sensors_fresh(self, now):
        return len(self.samples) == 2 and all(now - t < 0.060 for t, _ in self.samples.values())

    def goal(self, request):
        try:
            arguments(request)
        except (ValueError, TypeError, OverflowError) as e:
            self.get_logger().warning(str(e))
            return GoalResponse.REJECT
        now = time.monotonic()
        if self.active:
            self.get_logger().warning("Goal rejected: another primitive is active")
            return GoalResponse.REJECT
        if not self.sensors_fresh(now):
            self.get_logger().warning("Goal rejected: fresh joint and IMU readings required")
            return GoalResponse.REJECT
        if not self.heartbeat.fresh(request.console_session, request.challenge, now):
            self.get_logger().warning("Goal rejected: console challenge or session expired")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def accepted(self, handle):
        now = time.monotonic()
        request = handle.request
        if (self.active or not self.sensors_fresh(now) or
                not self.heartbeat.bind(request.console_session, request.challenge, now)):
            handle.execute(self.reject_expired)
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
        if not self.driving:
            self.policy.reset()
            self.blend_start = now
            joints = self.samples["joints"][1]
            pose = dict(zip(joints.name, joints.position))
            self.initial = np.array([pose[name] for name in JOINTS])
        self.driving = True
        self.mode = "RUNNING"
        handle.execute()

    def reject_expired(self, handle):
        handle.abort()
        return Primitive.Result(status="rejected", summary_json='{"reason":"goal expired or busy"}')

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
        self.done.set_result(Primitive.Result(status=status, summary_json=json.dumps(
            {"reason": reason, "mode": self.mode, "yaw": self.yaw})))
        self.active = None
        self.heartbeat.release()

    def stop(self, now, reason):
        if self.stop_time is None:
            self.stop_time, self.stop_reason = now, reason
            self.before_stop = self.twist.copy()
            self.mode = "RAMP_DOWN"

    def command(self, now):
        name = self.active.request.name
        if not self.heartbeat.check(now):
            self.stop(now, "console heartbeat expired")
        elif self.active.is_cancel_requested:
            self.stop(now, "cancel requested")
        elif name == "walk":
            if now - self.start >= self.args["duration"]:
                self.stop(now, "duration reached")
            elif self.stop_time is None:
                self.twist[0] = self.args["speed"]
        elif name == "turn":
            self.turn_travel += math.remainder(self.yaw - self.last_yaw, 2 * math.pi)
            self.last_yaw = self.yaw
            error = self.args["angle"] - self.turn_travel
            if abs(error) < 0.04:
                self.stop(now, "angle reached")
            elif now - self.start >= 2 + 4 * abs(self.args["angle"]):
                self.stop(now, "turn timeout")
            elif self.stop_time is None:
                self.twist[2] = np.clip(2 * error, -0.5, 0.5)
        elif now - self.start >= 1.0:
            self.stop(now, "stand")
        if self.stop_time is not None:
            # Apply the first reduction on the expiry tick itself.
            fraction = max(0., 1 - (now - self.stop_time + PERIOD) / RAMP_SECONDS)
            self.twist[:] = self.before_stop * fraction
            if fraction == 0:
                self.mode = "SETTLING"

    def tick(self):
        if not self.driving:
            return
        now = time.monotonic()
        if not self.sensors_fresh(now):
            self.mode = "SENSOR_FAULT"
            self.driving = False
            self.twist.fill(0)
            if self.active:
                self.finish("rejected", "stale sensor input")
            return
        if self.active:
            self.command(now)
        joints = self.samples["joints"][1]
        gyro, gravity = self.samples["imu"][1]
        target = self.policy.targets(gyro, gravity, joints.name, joints.position, joints.velocity,
                                     self.twist, [0.]*4, [0.]*6, 0.)
        blend = min(1., now - self.blend_start)
        target = self.initial + blend * (target - self.initial)
        msg = JointState(name=list(JOINTS), position=target.tolist())
        msg.header.stamp = self.get_clock().now().to_msg()
        self.targets_pub.publish(msg)
        if self.active:
            self.publish_feedback(now)
        if self.active and self.stop_time == now and self.stop_reason == "console heartbeat expired":
            sent = self.heartbeat.sessions[self.heartbeat.owner].last
            age_ms = (time.monotonic() - sent) * 1000
            self.get_logger().info(f"Heartbeat expired: first ramp target published {age_ms:.2f} ms "
                                   f"after last echoed challenge issuance; twist={self.twist.tolist()}")
        if self.active and self.stop_time is not None and now - self.stop_time >= RAMP_SECONDS + SETTLE_SECONDS:
            self.mode = "STAND"
            status = {"console heartbeat expired": "cancelled", "cancel requested": "cancelled",
                      "turn timeout": "timeout"}.get(self.stop_reason, "success")
            self.finish(status, self.stop_reason)

    def publish_feedback(self, now):
        if now - self.last_feedback < 0.10:
            return
        name = self.active.request.name
        if name == "walk":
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
