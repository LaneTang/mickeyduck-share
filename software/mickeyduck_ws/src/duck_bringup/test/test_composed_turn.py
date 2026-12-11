"""Exercise real ROS actions and independent safety callbacks with simulated devices."""

from contextlib import ExitStack
import json
import os
from pathlib import Path
import time
import threading

import numpy as np
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from duck_bringup.container import FastPath
from duck_control.buses import Calibration, NAMES
from duck_control.controller import LocalController
from duck_core.ports.imu import ImuReading
from duck_executor.executor_node import PrimitiveExecutor, PERIOD
from duck_executor.policy_runtime import HOME
from duck_interfaces.action import Primitive
from duck_sensors.sensor_node import SensorNode


@pytest.mark.skipif("DUCK_TRIAL1_ONNX" not in os.environ, reason="requires local Trial 1 ONNX")
def test_composed_motion_and_console_loss(monkeypatch):
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "OFF")
    config = Path(__file__).resolve().parents[1] / "config"
    args = ["--ros-args", "-p", "policy_path:="+os.environ["DUCK_TRIAL1_ONNX"]]
    rclpy.init(args=args, domain_id=171)
    with ExitStack() as stack:
        stack.callback(rclpy.shutdown)
        cal = Calibration(config, True)
        sensor = SensorNode(config, cal, NAMES, True)
        stack.callback(sensor.destroy_node)
        stack.callback(sensor.close)
        control = LocalController(cal, True, HOME)
        stack.callback(control.destroy_node)
        stack.callback(control.close)
        actor = PrimitiveExecutor(control, sensor)
        stack.callback(actor.destroy_node)
        client = Node("turn_test_client")
        stack.callback(client.destroy_node)
        loop = SingleThreadedExecutor()
        stack.callback(loop.shutdown)
        for node in (actor, client):
            loop.add_node(node)
        safety = SingleThreadedExecutor()
        safety.add_node(control)
        safety.add_node(sensor)
        fast = FastPath(control, sensor, actor)
        fast.timer = control.create_timer(PERIOD, fast.frame, clock=actor.steady)
        motor_thread = threading.Thread(target=safety.spin, name="test-motor-safety")
        motor_thread.start()
        stack.callback(motor_thread.join)
        stack.callback(safety.shutdown)
        action = ActionClient(client, Primitive, "/primitive")
        session = "a"*32
        echo = client.create_publisher(String, "/console/heartbeat", 1)
        challenge = []

        echo_enabled = True

        def reply(msg):
            challenge[:] = [msg.data]
            if echo_enabled:
                echo.publish(String(data=session+"/"+msg.data))

        client.create_subscription(String, "/console/challenge", reply, 1)

        def until(condition, timeout=4.):
            deadline = time.monotonic()+timeout
            while not condition() and time.monotonic() < deadline:
                loop.spin_once(timeout_sec=.01)
            assert condition()

        def send_goal(primitive, **args):
            until(lambda: actor.heartbeat.fresh(session, challenge[0], time.monotonic()))
            goal = Primitive.Goal(name=primitive, args_json=json.dumps(args),
                                  console_session=session, challenge=challenge[0])
            future = action.send_goal_async(goal)
            until(future.done)
            handle = future.result()
            assert handle.accepted
            return handle.get_result_async()

        until(lambda: actor.mode == "READY" and challenge and action.server_is_ready())
        result = send_goal("turn", angle=0.35)
        until(lambda: actor.twist[2] > 0.2)
        assert actor.yaw == 0 and not result.done()
        # A fixture representing the body turning at 0.5 rad/s.
        sensor.device.read = lambda: ImuReading(np.array([0., 0., .5]), np.array([0., 0., -1.]))
        until(lambda: actor.stop_time is not None)
        assert abs(actor.turn_travel-.35) < .04
        until(lambda: time.monotonic() - actor.stop_time > 0.55)
        assert actor.mode == "SETTLING" and not result.done()
        sensor.device.read = lambda: ImuReading(np.zeros(3), np.array([0., 0., -1.]))
        until(result.done)
        outcome = result.result().result
        assert outcome.status == "success"
        assert json.loads(outcome.summary_json)["reason"] == "angle reached"

        # A completed direct command can still be holding a joint away from stand.
        result = send_goal("joint", name="mouth", angle=0.4)
        until(result.done)
        assert result.result().result.status == "success" and actor.hold
        echo_enabled = False
        until(lambda: actor.mode == "RAMP_DOWN")
        assert time.monotonic() - actor.hold_session.last < 0.200
        echo_enabled = True
        until(lambda: actor.mode == "STAND" and actor.hold is None)

        # Stop all policy callbacks and owner echoes in the middle of a walking
        # inference. Only the acquisition / motor thread can actuate during the wait.
        result = send_goal("walk", speed=0.1, duration=4)
        until(lambda: actor.twist[0] > 0.05)
        echo_enabled = False
        motor_write = threading.Event()
        writes = []
        infer = actor.policy.targets
        write = control.boards.write

        def record(target):
            previous = control.commanded.copy()
            write(target)
            writes.append((threading.current_thread(), time.monotonic(), previous, target.copy()))
            if threading.current_thread() is motor_thread:
                motor_write.set()

        def stall(*args):
            actor.policy.targets = infer
            assert motor_write.wait(0.4), "no independent stand write during stalled inference"
            return np.full(15, 1.0)

        monkeypatch.setattr(control.boards, "write", record)
        monkeypatch.setattr(actor.policy, "targets", stall)
        until(motor_write.is_set)
        thread, applied, previous, reduced = writes[0]
        elapsed_ms = (applied - control.console_session.last) * 1000
        print(f"Stalled walking inference: first independent stand write {elapsed_ms:.2f} ms")
        assert thread is motor_thread and 150 <= elapsed_ms < 200
        assert np.linalg.norm(reduced-control.stand_target) < np.linalg.norm(previous-control.stand_target)
        assert all(thread is motor_thread for thread, *_ in writes), "late walking output reached a bus"
        until(result.done)
        assert result.result().result.status == "cancelled"
        assert actor.mode == "STAND" and control.armed and not control.fault

        echo_enabled = True
        result = send_goal("walk", speed=0.1, duration=0.15)
        until(lambda: actor.active and actor.stop_reason == "duration reached")
        echo_enabled = False
        until(result.done)
        assert result.result().result.status == "cancelled"
        assert actor.mode == "STAND" and not control.fault

        # Motion persists after the command reaches zero. Report a timeout and
        # keep balancing until the body actually settles before taking another goal.
        echo_enabled = True
        monkeypatch.setattr("duck_executor.executor_node.SETTLE_TIMEOUT", 0.55)
        result = send_goal("walk", speed=0.1, duration=0.12)
        until(lambda: actor.twist[0] > 0.05)
        sensor.device.read = lambda: ImuReading(np.array([0., 0., .5]), np.array([0., 0., -1.]))
        until(result.done)
        assert result.result().result.status == "timeout"
        assert actor.mode == "SETTLING" and actor.driving and np.all(actor.twist == 0.)
        rejected = send_goal("walk", speed=0.1, duration=0.12)
        until(rejected.done)
        assert rejected.result().result.status == "rejected"
        sensor.device.read = lambda: ImuReading(np.zeros(3), np.array([0., 0., -1.]))
        until(lambda: actor.mode == "STAND")
