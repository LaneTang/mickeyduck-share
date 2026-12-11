import json
import sys
import tempfile
import unittest
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from run_bench import run_batch, CONDITIONS


class FakeBackend:
    def __init__(self):
        self.t = 0
        self.score = SimpleNamespace(success=False, failure=None, metrics={})

    def reset(self, layout):
        self.layout = layout

    def now(self):
        return self.t

    def observe(self):
        return dict(tag={"seen": False}, fell=False, tilt_deg=0,
                    last={"status": "idle"})

    def execute(self, action, timeout):
        self.t += 1
        self.score.success = True
        return {"status": "success"}

    def stop(self):
        pass


def card():
    return dict(card="fixture", version=1, params={}, start="START", budget={"max_time_s": 60, "max_steps": 4},
                states={"START": dict(action={"name": "stand"}, expect="True", next="DONE", on_fail="START")})


class BenchmarkTests(unittest.TestCase):
    def test_same_seeds_all_conditions_and_planner_completion(self):
        backends, requests = [], []
        @contextmanager
        def factory(seed):
            backend = FakeBackend()
            backends.append(backend)
            try:
                yield backend
            finally:
                backend.closed = True
        def planner(request, timeout):
            requests.append(request)
            return ({"done": True, "tokens": 3} if request["recent"] else
                    {"primitive": {"name": "stand"}, "tokens": 7})
        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory)/"batch"
            result = run_batch(card(), [10000, 10001], CONDITIONS, out, "p1", factory, planner)
            self.assertEqual(len(backends), 6)
            self.assertTrue(all(b.closed for b in backends))
            self.assertEqual(backends[0].layout, backends[1].layout)
            self.assertEqual(backends[1].layout, backends[2].layout)
            self.assertNotEqual(backends[0].layout, backends[3].layout)
            self.assertEqual(len(list(out.glob("*.jsonl"))), 6)
            groups = {g["condition"]: g for g in result["groups"]}
            self.assertEqual(groups["llm-only"]["mean_llm_calls"], 2)
            self.assertEqual(groups["llm-only"]["mean_tokens"], 10)
            self.assertTrue(all(g["success_pct"] == 100 for g in groups.values()))
            self.assertTrue(all("card" not in r and "memory" not in r and "layout" not in r for r in requests))

    def test_missing_planner_rejected_before_output_creation(self):
        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory)/"batch"
            with self.assertRaises(ValueError):
                run_batch(card(), [10000], CONDITIONS, out, "p1", None)
            self.assertFalse(out.exists())

    def test_planner_claim_without_score_is_not_success(self):
        @contextmanager
        def factory(seed):
            yield FakeBackend()
        with tempfile.TemporaryDirectory() as directory:
            result = run_batch(card(), [10000], ["llm-only"], Path(directory)/"batch", "p1", factory,
                               lambda request, timeout: {"done": True, "tokens": 2})
            self.assertEqual(result["groups"][0]["success_pct"], 0)
            self.assertEqual(result["groups"][0]["card_complete"], 0)
            self.assertEqual(result["groups"][0]["planner_complete"], 1)

    def test_fallback_completion_is_not_card_completion(self):
        @contextmanager
        def factory(seed):
            yield FakeBackend()
        template = card()
        template["escalate_when"] = ["True"]
        with tempfile.TemporaryDirectory() as directory:
            result = run_batch(template, [10000], ["card+llm"], Path(directory)/"batch", "p1", factory,
                               lambda request, timeout: {"done": True, "tokens": 2})
            self.assertEqual(result["groups"][0]["card_complete"], 0)
            self.assertEqual(result["groups"][0]["planner_complete"], 1)

    def test_planner_task_uses_bound_card_parameters(self):
        @contextmanager
        def factory(seed):
            yield FakeBackend()
        requests = []
        def planner(request, timeout):
            requests.append(request)
            return {"done": True}
        template = card()
        template["params"] = dict(standoff_m=.4, arrive_tol_m=.02, face_tol_rad=0.5235987755982988)
        with tempfile.TemporaryDirectory() as directory:
            run_batch(template, [10000], ["llm-only"], Path(directory)/"batch", "p1", factory, planner)
        self.assertIn("0.38–0.42 m", requests[0]["task"])
        self.assertIn("<=30 degrees", requests[0]["task"])


    def test_planner_timeout_is_configurable(self):
        timeouts = []
        @contextmanager
        def factory(seed):
            yield FakeBackend()
        def planner(request, timeout):
            timeouts.append(timeout)
            return {"done": True, "tokens": 1}
        with tempfile.TemporaryDirectory() as directory:
            run_batch(card(), [10000], ["llm-only"], Path(directory)/"a", "p1", factory, planner)
            run_batch(card(), [10000], ["llm-only"], Path(directory)/"b", "p1", factory, planner,
                      planner_timeout_s=300)
        # Default 30 s; raised limit is still capped by the remaining task budget (60 s here).
        self.assertEqual(timeouts, [30.0, 60])


if __name__ == "__main__":
    unittest.main()
