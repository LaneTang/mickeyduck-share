import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from episode_log import EpisodeLog


class EpisodeLogTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name) / "episode.jsonl"

    def create(self):
        return EpisodeLog(self.path, mode="sim", policy_id="fixture",
                          card_id="desk_aruco@2", condition="card-only", split="test")

    def test_existing_episode_is_never_overwritten(self):
        logger = self.create()
        logger.finish("timeout")
        original = self.path.read_bytes()
        with self.assertRaises(FileExistsError):
            self.create()
        self.assertEqual(self.path.read_bytes(), original)

    def test_every_record_carries_identity_and_invalid_float_becomes_null(self):
        logger = self.create()
        logger.write("turn", observation={"voltage": float("nan")}, primitive={"name": "stand", "args": {}})
        logger.finish("card_complete")
        rows = [json.loads(line) for line in self.path.read_text().splitlines()]
        self.assertEqual([r["type"] for r in rows], ["start", "turn", "episode"])
        self.assertEqual(len({r["episode_id"] for r in rows}), 1)
        self.assertTrue(all(r["mode"] == "sim" and r["card_id"] == "desk_aruco@2" for r in rows))
        self.assertIsNone(rows[1]["observation"]["voltage"])

    def test_closed_episode_rejects_new_events(self):
        logger = self.create()
        logger.finish("timeout")
        with self.assertRaises(RuntimeError):
            logger.write("turn")

    def test_planner_usage_is_recorded_once(self):
        logger = self.create()
        logger.planner({"state": "SEARCH"}, {"resume": "ALIGN"}, tokens=123)
        logger.finish("card_complete")
        end = json.loads(self.path.read_text().splitlines()[-1])
        self.assertEqual((end["llm_calls"], end["tokens"]), (1, 123))


if __name__ == "__main__":
    unittest.main()
