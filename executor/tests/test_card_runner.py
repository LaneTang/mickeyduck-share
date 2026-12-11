import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from card_runner import CardRunner
from card_expressions import evaluate
from episode_log import EpisodeLog


class Fake:
    def __init__(self, observations):
        self.observations = observations
        self.index = 0
        self.actions = []
        self.stopped = False

    def now(self):
        return self.index

    def observe(self):
        return self.observations[min(self.index, len(self.observations)-1)]

    def execute(self, action, timeout):
        self.actions.append(action)
        self.index += 1
        return {"status": "success"}

    def stop(self):
        self.stopped = True


def observation(seen=True):
    return {"tag": {"seen": seen, "fresh": seen, "goal_x_m": .1, "goal_y_m": 0},
            "fell": False, "tilt_deg": 0, "last": {"status": "success"}}


def card():
    return {"card": "test", "version": 1, "start": "SEARCH", "budget": {"max_steps": 10, "max_time_s": 60,
            "max_recoveries": 2}, "states": {"SEARCH": {"action": {"name": "turn", "args": {"angle": ".5"}},
            "expect": "obs.tag.seen", "next": "DONE", "on_fail": "SEARCH", "max_visits": 12}}}


class Tests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name)/"episode.jsonl"
        self.log = EpisodeLog(self.path, mode="sim", policy_id="test", card_id="test@1",
                              condition="card+llm", split="test")

    def test_done_logs_evaluated_arguments(self):
        fake = Fake([observation(), observation()])
        self.assertEqual(CardRunner(card(), fake, self.log).run(), "card_complete")
        rows = [json.loads(x) for x in self.path.read_text().splitlines()]
        self.assertEqual(rows[1]["primitive"]["args"]["angle"], .5)
        self.assertEqual(rows[1]["sim_start_s"], 0)
        self.assertEqual(rows[1]["sim_end_s"], 1)
        self.assertEqual(rows[-1]["sim_time_s"], 1)
        self.assertTrue(fake.stopped)

    def test_fall_after_action_cannot_complete_card(self):
        fallen = observation()
        fallen["fell"] = True
        fake = Fake([observation(), fallen])
        self.assertEqual(CardRunner(card(), fake, self.log).run(), "human_required")

    def test_exact_recovery_budget(self):
        fake = Fake([observation(False)]*4)
        outcome = CardRunner(card(), fake, self.log).run()
        self.assertEqual(outcome, "human_required")
        self.assertEqual(len(fake.actions), 2)

    def test_successful_search_turns_reset_progress(self):
        c = card()
        c["budget"]["max_steps"] = 20
        c["escalate_when"] = ["steps_without_progress >= 5"]
        c["states"]["SEARCH"].update(expect="True", next="DONE if obs.tag.seen else SEARCH")
        fake = Fake([observation(False)]*11 + [observation()])
        runner = CardRunner(c, fake, self.log, condition="card-only")
        self.assertEqual(runner.run(), "card_complete")
        self.assertEqual(len(fake.actions), 11)
        self.assertEqual(runner.steps_without_progress, 0)
        self.assertEqual(runner.last_progress, 11)

    def test_initial_observation_without_last(self):
        c = card()
        c["human_when"] = ["obs.last.status == 'fault'"]
        initial = observation()
        del initial["last"]
        fake = Fake([initial, observation()])
        self.assertEqual(CardRunner(c, fake, self.log).run(), "card_complete")
        self.assertNotIn("last", initial)

    def test_observed_fault_survives_successful_action_result(self):
        faulty = observation()
        faulty["last"] = {"status": "fault", "reason": "LOW_VOLTAGE"}
        fake = Fake([observation(), faulty])
        self.assertEqual(CardRunner(card(), fake, self.log).run(), "human_required")
        rows = [json.loads(x) for x in self.path.read_text().splitlines()]
        self.assertEqual(rows[1]["observation"]["last"]["reason"], "LOW_VOLTAGE")

    def test_failed_llm_twice_requires_human(self):
        def planner(request, timeout):
            raise ValueError("bad reply")
        fake = Fake([observation(False)]*8)
        outcome = CardRunner(card(), fake, self.log, planner).run()
        self.assertEqual(outcome, "human_required")
        self.assertEqual(len(fake.actions), 2)

    def test_guard_precedes_unseen_tag_argument(self):
        c = card()
        c["states"]["SEARCH"].update(guard="obs.tag.seen", guard_fail="SAFE",
                                    action={"name": "turn", "args": {"angle": "obs.tag.missing"}})
        c["states"]["SAFE"] = dict(action={"name": "stand"}, expect="True", next="DONE", on_fail="SAFE")
        fake = Fake([observation(False), observation()])
        self.assertEqual(CardRunner(c, fake, self.log).run(), "card_complete")
        self.assertEqual(fake.actions, [{"name": "stand", "args": {}}])

    def test_expressions_deny_code_and_objects(self):
        for expression in ("__import__('os')", "obs.__class__", "(1).__class__", "[0]*1000000000",
                           "2**1000000000", "math.__dict__"):
            with self.assertRaises((ValueError, KeyError)):
                evaluate(expression, {"obs": {}})
        self.log.finish("test")

    def test_nonfinite_logs_are_valid_json(self):
        self.log.write("turn", value=float("nan"))
        self.log.finish("test")
        self.assertIsNone(json.loads(self.path.read_text().splitlines()[1])["value"])




class SuppliedCardTests(unittest.TestCase):
    def test_v2_reaches_done_with_recorded_observations(self):
        import yaml
        template = yaml.safe_load((Path(__file__).resolve().parents[2]/"cards/desk_aruco.yaml").read_text())
        states = []
        for dist in (.4, .4, .4, .02, .02, .02):
            obs = observation()
            obs["tag"].update(goal_x_m=dist, normal_yaw_rad=0., plane_dist_m=.2, lateral_m=0.)
            obs["still_s"] = 2.
            obs["tof_m"] = None
            states.append(obs)
        with tempfile.TemporaryDirectory() as directory:
            log = EpisodeLog(Path(directory)/"e.jsonl", mode="sim", policy_id="fixture",
                             card_id="desk_aruco@2", condition="card-only", split="test")
            fake = Fake(states)
            self.assertEqual(CardRunner(template, fake, log, condition="card-only").run(), "card_complete")
            self.assertEqual([a["name"] for a in fake.actions], ["turn","turn","walk","turn","look"])


if __name__ == "__main__":
    unittest.main()
