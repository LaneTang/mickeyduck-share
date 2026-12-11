"""Exercise the controller with duck_core's three fake bus objects, including the final writes."""

from pathlib import Path
from types import SimpleNamespace
import math
import shutil
import time

import numpy as np
import pytest
import rclpy
import yaml
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from duck_control.buses import Calibration, NAMES, ServoBoards
from duck_control.controller import LocalController
from duck_executor.policy_runtime import HOME
from duck_executor.primitives.policy import turn

CONFIG = Path(__file__).resolve().parents[1] / "config"


@pytest.fixture
def controller(monkeypatch):
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "OFF")
    rclpy.init(domain_id=169)
    c = LocalController(Calibration(CONFIG, True), True, HOME)
    try:
        raw = c.read()
        c.observe(raw, np.zeros(15), [0., 0., -1.])
        assert c.arm()
        yield c
    finally:
        c.close()
        c.destroy_node()
        rclpy.shutdown()


def targets(c, q):
    msg = JointState(name=list(NAMES), position=list(q))
    msg.header.stamp = c.get_clock().now().to_msg()
    c.target(msg)
    return msg


def test_200ms_expiry_starts_rate_limited_stand_and_rejects_replay(controller, monkeypatch):
    c = controller
    now = c.last_feedback
    monkeypatch.setattr("duck_control.controller.time", SimpleNamespace(monotonic=lambda: now))
    msg = targets(c, np.full(15, 8.))
    before = c.commanded.copy()
    assert np.all(before <= 0.1 + 1e-10)
    now += 0.201
    c.last_feedback = now
    c.last_step -= 0.021
    c.target(msg)  # Duplicate ROS delivery must not refresh the watchdog.
    c.watchdog()
    assert c.fault == "COMMAND_EXPIRED"
    assert np.linalg.norm(c.commanded-HOME) < np.linalg.norm(before-HOME)
    assert np.max(np.abs(c.commanded-before)) <= 0.100001


def test_fresh_packet_after_expiry_cannot_resume_motion(controller):
    c = controller
    c.last_target = time.monotonic() - 0.201
    targets(c, np.full(15, 1.0))
    assert c.fault == "COMMAND_EXPIRED"
    np.testing.assert_allclose(c.commanded, np.clip(HOME, -0.1, 0.1))


def test_limits_at_final_write(controller):
    c = controller
    for _ in range(25):
        c.last_step -= 0.020
        targets(c, np.full(15, 8.0))
    np.testing.assert_allclose(c.commanded, c.cal.upper)
    for name, mapping in c.cal.by_board.items():
        for sid, i in mapping.items():
            assert c.boards.boards[name]._target[sid] == c.cal.upper[i]


def test_fall_and_estop_cut_all_buses(controller):
    c = controller
    raw = c.read()
    for _ in range(2):
        c.observe(raw, np.zeros(15), [1., 0., 0.])
    assert c.armed
    c.observe(raw, np.zeros(15), [1., 0., 0.])
    assert c.fault == "FELL"
    assert all(not b._torque for b in c.boards.boards.values())
    reply = c.estop(None, Trigger.Response())
    assert reply.success and c.fault == "ESTOP"
    assert not c.arm()


def test_relax_and_estop_from_armed(controller):
    c = controller
    assert all(b._torque for b in c.boards.boards.values())
    c.relax()
    assert all(not b._torque for b in c.boards.boards.values())
    assert c.arm()
    assert c.estop(None, Trigger.Response()).success
    assert all(not b._torque for b in c.boards.boards.values())
    targets(c, HOME)
    assert not c.armed


def test_low_battery_and_missing_joints(controller):
    c = controller
    next(iter(c.boards.boards.values())).voltage = 6.
    raw = c.read()
    for _ in range(c.limits.max_low_voltage_ticks):
        c.observe(raw, np.zeros(15), [0., 0., -1.])
    assert c.fault == "LOW_VOLTAGE"
    c.watchdog()
    raw.responding[0] = False
    c.observe(raw, np.zeros(15), [0., 0., -1.])
    assert c.fault == "SENSOR_FAULT" and not c.armed


def test_turn_closes_on_relative_yaw_across_seam():
    last, travel = 3.1, 0.
    for i in range(13):
        yaw = math.remainder(3.1+0.04*i, math.tau)
        rate, travel, reason = turn.step(0.50, i*0.1, yaw, last, travel)
        last = yaw
        if i < 12:
            assert rate > 0 and reason == ""
    assert travel == pytest.approx(0.48)
    assert reason == "angle reached"
    assert turn.step(-0.5, 5., 0., 0., 0.)[2] == "turn timeout"


def test_missing_hardware_calibration_fails_before_serial_open(tmp_path):
    joints = yaml.safe_load((CONFIG / "joints.yaml").read_text())
    joints["joints"][NAMES[0]]["sign"] = None
    (tmp_path / "joints.yaml").write_text(yaml.safe_dump(joints))
    shutil.copyfile(CONFIG / "limits.yaml", tmp_path / "limits.yaml")
    with pytest.raises(ValueError, match=f"{NAMES[0]}: measured model zero"):
        Calibration(tmp_path, False)


def test_unconfirmed_estop_retries_without_rearming(controller, monkeypatch):
    c = controller
    board = next(iter(c.boards.boards.values()))
    real = board.set_torque

    def fail_once(enable):
        board.set_torque = real
        raise OSError("missing torque acknowledgement")

    monkeypatch.setattr(board, "set_torque", fail_once)
    reply = c.estop(None, Trigger.Response())
    assert not reply.success and c.fault == "TORQUE_OFF_UNCONFIRMED"
    assert not c.arm()
    c.off_retry = time.monotonic()
    c.watchdog()
    assert c.fault == "ESTOP" and all(not b._torque for b in c.boards.boards.values())


def test_position_gain_reads_working_register_and_reports_missing_servos():
    registers = {21: {20: (0, bytes([5])), 21: (0, bytes([5]))},
                 50: {20: (0, bytes([12])), 21: (1, bytes([5]))}}
    bus = SimpleNamespace(servo_ids=[20, 21, 22], _sync_read=lambda addr, length: registers[addr])
    boards = ServoBoards.__new__(ServoBoards)
    boards._all = lambda read: [read("L", bus)]
    assert ServoBoards.gains(boards, saved=True) == {20: 5, 21: 5, 22: None}
    assert ServoBoards.gains(boards) == {20: 12, 21: None, 22: None}


@pytest.mark.parametrize("reply", [(0, bytes([mode])) for mode in (1, 2, 3, 255)]
                         + [(1, bytes([4])), (0, b""), None])
def test_position_modes_reject_nonposition_or_unreadable_servos(reply):
    replies = {20: (0, bytes([0])), 21: (0, bytes([4]))}
    def sync_read(address, length):
        assert (address, length) == (33, 1)
        return replies
    bus = SimpleNamespace(servo_ids=[20, 21], _sync_read=sync_read)
    boards = ServoBoards.__new__(ServoBoards)
    boards._all = lambda read: [read("L", bus)]
    assert boards.position_modes() == {20: 0, 21: 4}
    if reply is None:
        del replies[21]
    else:
        replies[21] = reply
    with pytest.raises(ValueError, match=r"mode\[33\]: \{21:"):
        boards.position_modes()
