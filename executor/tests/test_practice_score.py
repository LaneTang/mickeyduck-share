import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from task_score import DeskScore
from compile_card import compile_candidate


class ScoreTests(unittest.TestCase):
    def test_success_requires_stillness_and_no_contact(self):
        score = DeskScore()
        truth = SimpleNamespace(t=0., mouth_tip=[.35, 0, 0], trunk_pos=[.3, 0, 0],
                                yaw=0., speed=0., fell=False, touched_tag=False)
        score.update(truth)
        self.assertFalse(score.success)
        truth.t = 2.
        score.update(truth)
        self.assertTrue(score.success)
        truth.touched_tag = True
        score.update(truth)
        self.assertFalse(score.success)

    def test_failure_latches(self):
        score = DeskScore()
        truth = SimpleNamespace(t=0., mouth_tip=[.35, 0, 0], trunk_pos=[.8, 0, 0],
                                yaw=0., speed=0., fell=False, touched_tag=False)
        score.update(truth)
        truth.trunk_pos[0] = .3
        truth.t = 3.
        score.update(truth)
        self.assertEqual(score.failure, "left_desk")
        self.assertFalse(score.success)

    def test_candidate_requires_distinct_successes_from_one_policy(self):
        with tempfile.TemporaryDirectory() as directory:
            paths = []
            for i in range(3):
                path = Path(directory)/f"{i}.jsonl"
                rows = [dict(type="start", episode_id=str(i), policy_id="p1", split="practice"),
                        dict(type="episode", episode_id=str(i), outcome="success")]
                path.write_text("\n".join(json.dumps(r) for r in rows))
                paths.append(path)
            template = {"version": 2, "memory": {"k_walk": .6}}
            with self.assertRaises(ValueError):
                compile_candidate(template, paths[:2])
            with self.assertRaises(ValueError):
                compile_candidate(template, [paths[0]]*3)
            candidate = compile_candidate(template, paths)
            self.assertEqual(candidate["policy_id"], "p1")
            self.assertFalse(candidate["reviewed"])
            paths[2].write_text(paths[2].read_text().replace('"p1"', '"p2"'))
            with self.assertRaises(ValueError):
                compile_candidate(template, paths)


if __name__ == "__main__":
    unittest.main()
