"""Command arbitration tests; fake policy thread, no hardware or serial access."""
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from policy_test import PolicyRunner


class FakeThread:
    def __init__(self, **kwargs):
        pass

    def start(self):
        pass

    def join(self, timeout=None):
        pass

    def is_alive(self):
        return False


class OwnerTests(unittest.TestCase):
    def setUp(self):
        self.torques = []
        hardware = SimpleNamespace(all_ids=lambda: [23], torque=lambda ids, on: self.torques.append(on))
        calibration = {"policy_map": {"left_knee": {"sign_checked": True}}}
        self.runner = PolicyRunner(hardware, lambda: calibration, lambda value: None, threading.Lock())
        self.runner.model = SimpleNamespace(info=lambda: {}, path="fake", joints=["left_knee"])
        self.runner._id_table = [("left_knee", 23)]
        self.runner.mapping = lambda: {"left_knee": (23, 1, 2048)}
        self.runner.imu_R = lambda: np.eye(3)
        self.addCleanup(patch.stopall)
        patch("policy_test.threading.Thread", FakeThread).start()

    def start(self):
        return self.runner.start("shadow")["command_token"]

    def test_other_page_cannot_overwrite_command_or_extend_heartbeat(self):
        token = self.start()
        self.runner.set_cmd(vx=.1, command_token=token)
        before = self.runner.heartbeat
        for intruder in (None, "stale-browser-token"):
            with self.assertRaises(ValueError):
                self.runner.set_cmd(vx=.02, vy=.03, command_token=intruder)
            self.assertEqual(self.runner.cmd, dict(vx=.1, vy=0., wz=0.))
            self.assertEqual(self.runner.heartbeat, before)

    def test_new_run_rotates_owner_and_starts_at_zero(self):
        self.runner.status = {"ticks": 80}
        first = self.start()
        self.assertEqual(self.runner.summary()["status"], {})
        self.assertEqual(self.runner.summary()["command_generation"], 1)
        self.runner.set_cmd(vx=.1, command_token=first)
        self.runner.stop()
        second = self.start()
        self.assertNotEqual(first, second)
        self.assertEqual(self.runner.cmd, dict(vx=0., vy=0., wz=0.))
        with self.assertRaises(ValueError):
            self.runner.set_cmd(vx=.1, command_token=first)
        self.runner.set_cmd(vy=.02, command_token=second)

    def test_active_settings_require_owner_but_idle_settings_do_not(self):
        self.runner.set_settings(smooth=.3)
        token = self.start()
        with self.assertRaises(ValueError):
            self.runner.set_settings(smooth=1.)
        self.assertEqual(self.runner.settings["smooth"], .3)
        self.runner.set_settings(smooth=.5, command_token=token)
        self.assertEqual(self.runner.settings["smooth"], .5)

    def test_estop_and_fault_revoke_owner_without_requiring_token(self):
        token = self.start()
        self.runner.estop()
        self.assertEqual(self.torques, [False])
        with self.assertRaises(ValueError):
            self.runner.set_cmd(command_token=token)
        token = self.start()
        self.runner._fault("shadow", "fake fault")
        self.assertIsNone(self.runner.command_token)
        with self.assertRaises(ValueError):
            self.runner.set_cmd(command_token=token)

    def test_status_does_not_expose_token(self):
        token = self.start()
        self.assertNotIn(token, repr(self.runner.summary()))

    def test_nonfinite_command_does_not_refresh_owner(self):
        token = self.start()
        before = self.runner.heartbeat
        with self.assertRaises(ValueError):
            self.runner.set_cmd(vx=float("nan"), command_token=token)
        self.assertEqual(self.runner.heartbeat, before)


if __name__ == "__main__":
    unittest.main()
