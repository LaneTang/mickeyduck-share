import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from task_layout import MIN_START_IN_FRONT_M, front_distance, sample_layout


class LayoutFrontTests(unittest.TestCase):
    def test_every_layout_starts_in_front_of_the_tag(self):
        for split, seeds in (("practice", range(0, 1000)), ("test", range(10000, 12000))):
            for seed in seeds:
                layout = sample_layout(seed, split)
                self.assertGreaterEqual(front_distance(layout["robot_pose"], layout["tag_pose"]), MIN_START_IN_FRONT_M)

    def test_same_seed_same_layout(self):
        self.assertEqual(sample_layout(10007, "test"), sample_layout(10007, "test"))


if __name__ == "__main__":
    unittest.main()
