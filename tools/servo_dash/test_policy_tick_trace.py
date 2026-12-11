"""Fake hardware only. No serial imports or access to the real robot."""
import math
import threading
import time
import unittest

import numpy as np

from policy_test import PolicyRunner, COUNTS_PER_RAD
from policy_trace import PolicyTrace


class Model:
    joints = ["left_knee"]
    home = np.zeros(1)
    act_len = 1
    scale = 1.
    path = "fake.onnx"

    def build_obs(self, *args):
        return None

    def act(self, obs):
        return np.array([.1])


class Hardware:
    def __init__(self, tilted=False, silent=False, stale=False):
        self.tilted = tilted
        self.silent, self.stale = silent, stale
        self.reads = 0
        self.goals = []
        self.torques = []

    def read_positions(self, ids):
        self.reads += 1
        if self.reads == 8:
            self.runner.mode = "idle"
        return {sid: None if self.silent and self.reads > 1 else 2048 for sid in ids}

    def write_goals(self, goals):
        self.goals.append(dict(goals))

    def torque(self, ids, on):
        self.torques.append(on)

    def limits(self, sid):
        return 0, 4095

    def all_ids(self):
        return [23]

    def imu(self):
        return time.time()-(1 if self.stale else 0), [0., 0., .02], ([math.sqrt(.75), 0., .5] if self.tilted else [0., 0., 1.])


class TraceTests(unittest.TestCase):
    def run_fake(self, mode="live", tilted=False, silent=False, stale=False):
        hw = Hardware(tilted, silent, stale)
        runner = PolicyRunner(hw, lambda: {}, lambda value: None, threading.Lock())
        runner.model = Model()
        runner.mode = mode
        runner.heartbeat = time.time()
        hw.runner = runner
        runner._loop(mode, {"left_knee": (23, 1, 2048)}, np.eye(3))
        return runner.trace_snapshot(), hw

    def test_records_every_tick_and_exact_written_goal(self):
        trace, hw = self.run_fake()
        ticks = [r for r in trace["records"] if r["type"] == "tick"]
        self.assertEqual(len(ticks), 7)
        self.assertEqual([r["tick"] for r in ticks], list(range(1, 8)))
        for record, write in zip(ticks, hw.goals[1:]):
            self.assertEqual(record["goal_raw"], [write[23]])
            self.assertAlmostEqual(record["goal_rad"][0], (write[23]-2048)/COUNTS_PER_RAD)
            self.assertEqual(record["q_rad"], [0.])
            self.assertEqual(record["policy_target_rad"], [.1])
            self.assertTrue(record["goal_written"])
            self.assertLessEqual(record["tick_start_mono_s"], record["read_end_mono_s"])
            self.assertLessEqual(record["read_end_mono_s"], record["infer_end_mono_s"])
            self.assertLessEqual(record["infer_end_mono_s"], record["write_end_mono_s"])

    def test_faulting_tick_is_preserved_without_claiming_a_write(self):
        trace, hw = self.run_fake(tilted=True)
        ticks = [r for r in trace["records"] if r["type"] == "tick"]
        self.assertEqual(len(ticks), 3)
        self.assertTrue(ticks[-1]["torque_off"])
        self.assertFalse(ticks[-1]["goal_written"])
        self.assertIsNone(ticks[-1]["goal_raw"])
        self.assertEqual(hw.torques[-1], False)
        self.assertEqual(trace["records"][-2]["type"], "fault")

    def test_shadow_does_not_report_or_perform_writes(self):
        trace, hw = self.run_fake(mode="shadow")
        self.assertEqual(hw.goals, [])
        self.assertTrue(all(not r["goal_written"] for r in trace["records"] if r["type"] == "tick"))

    def test_silent_servo_preserves_all_three_missed_reads(self):
        trace, hw = self.run_fake(silent=True)
        reads = [r for r in trace["records"] if r["type"] == "read_error"]
        self.assertEqual([r["consecutive"] for r in reads], [1, 2, 3])
        self.assertTrue(all(r["measured_raw"] == [None] for r in reads))
        self.assertIn("silent for 3 ticks", trace["records"][-2]["reason"])
        self.assertEqual(len(hw.goals), 1)  # Only the initial hold, no inferred policy goals.

    def test_stale_imu_preserves_sample_and_consume_times(self):
        trace, hw = self.run_fake(stale=True)
        event = next(r for r in trace["records"] if r["type"] == "imu_error")
        self.assertGreater(event["imu_read_wall_s"]-event["imu_sample_wall_s"], .9)
        self.assertEqual(len(hw.goals), 1)

    def test_ring_is_bounded_and_new_run_clears_it(self):
        trace = PolicyTrace(capacity=2)
        trace.begin(mode="shadow")
        for i in range(3):
            trace.append("tick", value=[i])
        snapshot = trace.snapshot()
        self.assertEqual(snapshot["dropped_records"], 1)
        self.assertEqual(len(snapshot["records"]), 2)
        snapshot["records"][0]["value"][0] = 999
        self.assertNotEqual(trace.snapshot()["records"][0]["value"], [999])
        run_id = snapshot["metadata"]["run_id"]
        trace.begin(mode="live")
        self.assertEqual(trace.snapshot()["records"], [])
        self.assertNotEqual(trace.snapshot()["metadata"]["run_id"], run_id)

    def test_export_requires_idle_to_avoid_control_loop_contention(self):
        runner = PolicyRunner(None, lambda: {}, lambda value: None, threading.Lock())
        runner.mode = "live"
        with self.assertRaises(ValueError):
            runner.trace_snapshot()
        runner.mode = "idle"
        runner.thread = type("FinishingThread", (), {"is_alive": lambda self: True})()
        with self.assertRaises(ValueError):
            runner.trace_snapshot()


if __name__ == "__main__":
    unittest.main()
