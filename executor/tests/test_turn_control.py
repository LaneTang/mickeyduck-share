import importlib.util
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from turn_control import step


class TurnTests(unittest.TestCase):
    def test_wrong_direction_never_completes(self):
        rate, travel, reason = step(.5, 1., -.6, 0., 0.)
        self.assertEqual((rate, travel, reason), (.5, -.6, ""))

    def test_signed_error_wrap_and_deadline(self):
        self.assertEqual(step(.5, 1., .48, 0., 0.)[2], "angle reached")
        self.assertAlmostEqual(step(.5, 1., .4, 0., 0.)[0], .2)
        self.assertEqual(step(-.5, 1., .1, 0., 0.)[0], -.5)
        self.assertAlmostEqual(step(.5, 1., -math.pi+.1, math.pi-.1, 0.)[1], .2)
        self.assertEqual(step(.5, 4., 0., 0., 0.)[2], "turn timeout")

    def test_matches_real_controller_when_numpy_available(self):
        try:
            import numpy
        except ImportError:
            self.skipTest("run in ROS/training environment for real-controller comparison")
        path = Path(__file__).resolve().parents[2]/"software/mickeyduck_ws/src/duck_executor/duck_executor/primitives/policy/turn.py"
        spec = importlib.util.spec_from_file_location("real_turn", path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        for angle in (-2., -.5, 0., .5, 2.):
            for elapsed in (0., 1., 10.):
                for yaw in (-3., -.3, .3, 3.):
                    args = (angle, elapsed, yaw, 2.9, .1)
                    self.assertEqual(step(*args), module.step(*args))


if __name__ == "__main__":
    unittest.main()
