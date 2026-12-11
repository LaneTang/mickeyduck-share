import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from bench_report import report, markdown


class ReportTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)

    def episode(self, name, outcome, split="test", policy="p1"):
        rows = [
            dict(type="start", episode_id=name, mode="sim", split=split, policy_id=policy, condition="card-only"),
            dict(type="episode", episode_id=name, outcome=outcome, time_s=10,
                 llm_calls=0, tokens=0, interventions=0, falls=0)]
        path = self.root/(name+".jsonl")
        path.write_text("\n".join(json.dumps(row) for row in rows))
        return path

    def test_practice_and_card_complete_do_not_inflate_success(self):
        paths = [self.episode("a", "success"), self.episode("b", "card_complete"),
                 self.episode("c", "success", split="practice")]
        row = report(paths)["groups"][0]
        self.assertEqual(row["episodes"], 2)
        self.assertEqual(row["success_pct"], 50)
        self.assertEqual(row["card_complete"], 1)

    def test_incomplete_and_malformed_metric_are_excluded(self):
        incomplete = self.root/"incomplete.jsonl"
        incomplete.write_text('{"type":"start"}\n')
        bad = self.episode("bad", "success")
        bad.write_text(bad.read_text().replace('"time_s": 10', '"time_s": "bad"'))
        result = report([incomplete, bad])
        self.assertEqual(result["groups"], [])
        self.assertEqual(len(result["excluded_incomplete_or_invalid"]), 2)

    def test_duplicate_and_policy_grouping(self):
        first = self.episode("first", "success")
        second = self.episode("second", "fail", policy="p2")
        data = report([first, first, second])
        self.assertEqual(len(data["groups"]), 2)
        self.assertEqual(sum(row["episodes"] for row in data["groups"]), 2)
        self.assertIn("Success %", markdown(data))

    def test_means_success_times_and_final_errors(self):
        paths = [self.episode("a", "success"), self.episode("b", "fail")]
        metrics = [dict(time_s=6, sim_time_s=2, llm_calls=2, tokens=40, falls=0, interventions=0,
                        final_range_m=.15, final_lateral_m=-.02, final_heading_rad=-.1),
                   dict(time_s=60, sim_time_s=40, llm_calls=4, tokens=80, falls=1, interventions=2,
                        final_range_m=.45, final_lateral_m=.1, final_heading_rad=.5)]
        for path, fields in zip(paths, metrics):
            rows = [json.loads(line) for line in path.read_text().splitlines()]
            rows[-1].update(fields)
            path.write_text("\n".join(json.dumps(r) for r in rows))
        row = report(paths)["groups"][0]
        self.assertEqual(row["llm_calls"], 6)
        self.assertEqual(row["mean_llm_calls"], 3)
        self.assertEqual(row["mean_tokens"], 60)
        self.assertEqual(row["mean_falls"], .5)
        self.assertEqual(row["mean_interventions"], 1)
        self.assertEqual(row["median_success_time_s"], 6)
        self.assertEqual(row["mean_sim_time_s"], 21)
        self.assertEqual(row["median_success_sim_time_s"], 2)
        self.assertEqual(row["sim_time_samples"], 2)
        self.assertAlmostEqual(row["median_final_plane_distance_error_m"], .15)
        self.assertAlmostEqual(row["median_final_lateral_error_m"], .06)
        self.assertAlmostEqual(row["median_final_heading_error_rad"], .3)
        self.assertEqual(row["final_heading_error_rad_samples"], 2)

    def test_missing_score_is_not_zero_error_or_success_time(self):
        data = report([self.episode("a", "card_complete")])
        row = data["groups"][0]
        self.assertIsNone(row["median_success_time_s"])
        self.assertIsNone(row["mean_sim_time_s"])
        self.assertEqual(row["sim_time_samples"], 0)
        self.assertIsNone(row["median_final_plane_distance_error_m"])
        self.assertEqual(row["final_plane_distance_error_m_samples"], 0)
        self.assertIn("—", markdown(data))


if __name__ == "__main__":
    unittest.main()
