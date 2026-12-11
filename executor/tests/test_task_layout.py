import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from task_layout import sample_layout
from task_score import DeskScore


class LayoutTests(unittest.TestCase):
    def test_seed_ranges_are_disjoint_and_reproducible(self):
        for seed, split in ((0, "practice"), (999, "practice"), (10000, "test")):
            self.assertEqual(sample_layout(seed, split), sample_layout(seed, split))
        for seed, split in ((10000, "practice"), (999, "test"), (1000, "practice"), (-1, "practice")):
            with self.assertRaises(ValueError):
                sample_layout(seed, split)
        poses = set()
        for seed in range(10000, 10050):
            x, y, yaw = sample_layout(seed, "test")["tag_pose"]
            self.assertTrue(.35 <= x <= .65 and -.25 <= y <= .25 and abs(yaw) <= math.pi/6)
            poses.add((x, y, yaw))
        self.assertEqual(len(poses), 50)

    def test_scoring_is_invariant_to_tag_translation_and_rotation(self):
        for yaw in (-.5, 0., .5):
            tx, ty = .4, .2
            c, s = math.cos(yaw), math.sin(yaw)
            def point(x, y):
                return [tx+c*x-s*y, ty+s*x+c*y, .15]
            truth = SimpleNamespace(t=0., mouth_tip=point(-.2, .01), trunk_pos=point(-.3, .03),
                                    yaw=yaw+.1, speed=0., fell=False, touched_tag=False,
                                    tag_pose=(tx, ty, yaw))
            score = DeskScore()
            score.update(truth)
            truth.t = 2.
            score.update(truth)
            self.assertTrue(score.success)
            self.assertAlmostEqual(score.metrics["final_range_m"], .2)
            self.assertAlmostEqual(score.metrics["final_lateral_m"], .03)
            self.assertAlmostEqual(score.metrics["final_heading_rad"], .1)
            truth.yaw += math.pi
            score.update(truth)
            self.assertFalse(score.success)


if __name__ == "__main__":
    unittest.main()
