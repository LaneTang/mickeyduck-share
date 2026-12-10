"""Run a real action through the composed fake graph; rotate only the IMU fixture."""

from contextlib import ExitStack
import json
import os
from pathlib import Path
import time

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
def test_turn_uses_measured_heading(monkeypatch):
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
        for node in (sensor, control, actor, client):
            loop.add_node(node)
        fast = FastPath(control, sensor, actor)
        fast.timer = control.create_timer(PERIOD, fast.frame, clock=actor.steady)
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

        until(lambda: actor.mode == "READY" and challenge and action.server_is_ready())
        goal = Primitive.Goal(name="turn", args_json='{"angle":0.35}',
                              console_session=session, challenge=challenge[0])
        future = action.send_goal_async(goal)
        until(future.done)
        handle = future.result()
        assert handle.accepted
        result = handle.get_result_async()
        until(lambda: actor.twist[2] > 0.2)
        assert actor.yaw == 0 and not result.done()
        # A fixture representing the body turning at 0.5 rad/s.
        sensor.device.read = lambda: ImuReading(np.array([0., 0., .5]), np.array([0., 0., -1.]))
        until(lambda: actor.stop_time is not None)
        assert abs(actor.turn_travel-.35) < .04
        sensor.device.read = lambda: ImuReading(np.zeros(3), np.array([0., 0., -1.]))
        until(result.done)
        outcome = result.result().result
        assert outcome.status == "success"
        assert json.loads(outcome.summary_json)["reason"] == "angle reached"


        # A completed direct command can still be holding a joint away from stand.
        goal = Primitive.Goal(name="joint", args_json='{"name":"mouth","angle":0.4}',
                              console_session=session, challenge=challenge[0])
        move = action.send_goal_async(goal)
        until(move.done)
        result = move.result().get_result_async()
        until(result.done)
        assert result.result().result.status == "success" and actor.hold
        echo_enabled = False
        until(lambda: actor.mode == "RAMP_DOWN")
        assert time.monotonic() - actor.hold_session.last < 0.200
        echo_enabled = True
        until(lambda: actor.mode == "STAND" and actor.hold is None)
