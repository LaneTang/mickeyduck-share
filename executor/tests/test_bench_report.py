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


if __name__ == "__main__":
    unittest.main()
