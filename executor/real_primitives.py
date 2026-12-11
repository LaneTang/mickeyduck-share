"""ROS action client with challenge heartbeat and fresh sensor grounding.

Constructing the client participates in console ownership. Run only with the
intended robot graph. Hardware is controlled exclusively through /primitive.
"""
import json
import math
import threading
import time
import uuid
from harness_result import result as primitive_result, Stillness

RUNTIME_FAULT_MODES = frozenset({"FELL", "SENSOR_FAULT", "LOW_VOLTAGE",
                                "COMMAND_EXPIRED", "ESTOP", "FAULT"})


class RealPrimitives:
    def __init__(self, params, grounding=None):
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String
        from sensor_msgs.msg import JointState, CompressedImage, Range, Imu
        from duck_interfaces.msg import RobotState
        from duck_interfaces.action import Primitive
        if grounding is None:
            from harness_observation import Grounding
            grounding = Grounding(params, real=True)
        self.grounding = grounding
        self.rclpy, self.Primitive, self.String = rclpy, Primitive, String
        self.context = rclpy.context.Context()
        rclpy.init(context=self.context)
        self.node = Node("task_card_" + uuid.uuid4().hex[:8], context=self.context)
        self.lock = threading.Lock()
        self.session = uuid.uuid4().hex
        self.sent, self.samples = {}, {}
        self.confirmed = -math.inf
        self.challenge = ""
        self.active = None
        self.stillness = Stillness()
        self.still_s = 0.
        self.last = {"status": "idle"}
        self.heartbeat = self.node.create_publisher(String, "/console/heartbeat", 1)
        self.node.create_subscription(String, "/console/challenge", self.on_challenge, 1)
        self.node.create_subscription(String, "/console/heartbeat_ack", self.on_ack, 10)
        for topic, kind, name in (("/robot_state", RobotState, "state"), ("/joint_states", JointState, "joints"),
                                  ("/camera/image/compressed", CompressedImage, "image"), ("/tof/range", Range, "tof"), ("/imu", Imu, "imu")):
            self.node.create_subscription(kind, topic, lambda msg, key=name: self.sample(key, msg),
                                          qos_profile_sensor_data)
        self.client = ActionClient(self.node, Primitive, "/primitive")
        self.executor = MultiThreadedExecutor(num_threads=3, context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def now(self):
        return time.monotonic()

    def sample(self, key, message):
        with self.lock:
            self.samples[key] = (self.now(), message)
            if key == "joints" and "imu" in self.samples:
                stamp, imu = self.samples["imu"]
                angular = imu.angular_velocity
                values = [angular.x, angular.y, angular.z] if self.now()-stamp < .1 else []
                self.still_s = self.stillness.update(self.now(), message.velocity, values)

    def on_challenge(self, message):
        now = self.now()
        with self.lock:
            self.challenge = message.data
            self.sent = {key: stamp for key, stamp in self.sent.items() if now-stamp < .15}
            self.sent[message.data] = now
        self.heartbeat.publish(self.String(data=f"{self.session}/{message.data}"))

    def on_ack(self, message):
        owner, _, token = message.data.partition("/")
        with self.lock:
            if owner == self.session and token in self.sent:
                self.confirmed = max(self.confirmed, self.sent[token])

    def wait(self, future, timeout):
        end = self.now() + max(0, timeout)
        while not future.done():
            if self.now() >= end:
                raise TimeoutError("ROS action response timeout")
            time.sleep(.005)
        return future.result()

    def execute(self, action, timeout=30):
        from harness_result import result as normalize
        self.last = normalize(**self._execute(action, timeout))
        return self.last

    def _execute(self, action, timeout=30):
        name, args = action["name"], action.get("args", {})
        if name == "stop":
            return self.stop()
        if name not in ("stage", "stand", "walk", "turn", "look", "home", "nod", "joint", "relax"):
            return {"status": "rejected", "reason": "unknown primitive"}
        if self.active:
            raise RuntimeError("another goal remains active")
        end = self.now() + timeout
        while self.now()-self.confirmed >= .15:
            if self.now() >= end:
                return {"status": "timeout", "reason": "heartbeat unconfirmed"}
            time.sleep(.01)
        if not self.client.wait_for_server(timeout_sec=min(3, max(0, end-self.now()))):
            return {"status": "timeout", "reason": "primitive server unavailable"}
        with self.lock:
            challenge = self.challenge
        goal = self.Primitive.Goal(name=name, args_json=json.dumps(args, allow_nan=False),
                                   console_session=self.session, challenge=challenge)
        # Keep the send future so a delayed acceptance can still be cancelled.
        pending = self.client.send_goal_async(goal)
        try:
            handle = self.wait(pending, end-self.now())
        except TimeoutError:
            pending.add_done_callback(lambda done: done.result().cancel_goal_async() if done.result().accepted else None)
            return {"status": "timeout", "reason": "goal acknowledgement timeout"}
        if not handle.accepted:
            return {"status": "rejected"}
        self.active = handle
        result_future = handle.get_result_async()
        try:
            result = self.wait(result_future, end-self.now()).result
            self.active = None
            summary = json.loads(result.summary_json)
            self.last = primitive_result(result.status, delta_yaw_rad=summary.get("delta_yaw", 0),
                                         tilt_deg=math.degrees(summary["tilt"]) if "tilt" in summary else None,
                                         voltage=summary.get("battery_voltage"), fell=result.status == "fell",
                                         reason=summary.get("reason", ""), runtime=summary)
        except TimeoutError:
            self.stop()
            self.last = {"status": "timeout", "reason": "primitive deadline"}
        return self.last

    def observe(self):
        import cv2
        import numpy as np
        end = self.now() + 3
        while True:
            with self.lock:
                samples = dict(self.samples)
            now = self.now()
            if all(key in samples and now-samples[key][0] < .25 for key in ("state", "joints")):
                break
            if now >= end:
                raise RuntimeError("fresh robot state and joint encoders unavailable")
            time.sleep(.02)
        state = samples["state"][1]
        if not all(math.isfinite(v) for v in (state.yaw, state.tilt)):
            raise RuntimeError("robot attitude unavailable")
        joints = samples["joints"][1]
        image = None
        image_t = 0
        if "image" in samples and now-samples["image"][0] < .3:
            image_t, message = samples["image"]
            if abs(image_t-samples["joints"][0]) < .15:
                decoded = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR)
                if decoded is not None:
                    image = cv2.cvtColor(decoded, cv2.COLOR_BGR2RGB)
        tag = self.grounding.tag(image, image_t, joints.position, joints.name)
        tof = None
        if "tof" in samples and now-samples["tof"][0] < .3:
            value = samples["tof"][1]
            if math.isfinite(value.range) and value.min_range <= value.range <= value.max_range:
                tof = float(value.range)
        fault = state.mode in RUNTIME_FAULT_MODES
        status = "fault" if fault else self.last["status"]
        last = dict(self.last, status=status)
        if fault:
            last["reason"] = state.mode
        return dict(tag=tag, tof_m=tof, yaw_rad=state.yaw, tilt_deg=math.degrees(state.tilt),
                    fell=state.fallen or state.mode == "FELL", voltage=state.battery_voltage, last=last,
                    runtime_mode=state.mode, still_s=self.still_s, stillness_source="encoder_gyro_proxy")

    def stop(self):
        if self.active is not None:
            handle = self.active
            self.wait(handle.cancel_goal_async(), 2)
            self.wait(handle.get_result_async(), 5)
            self.active = None
        return {"status": "cancelled"}

    def close(self):
        try:
            self.stop()
        finally:
            self.executor.shutdown(timeout_sec=2)
            self.thread.join(timeout=2)
            self.node.destroy_node()
            self.rclpy.shutdown(context=self.context)
