"""Run a task card one primitive at a time with bounded planner escalation."""
import argparse
import json
import math
import subprocess
import time
from collections import Counter
from pathlib import Path

import yaml

from card_expressions import evaluate
from episode_log import EpisodeLog


def distance(obs):
    tag = obs.get("tag") or {}
    if tag.get("seen"):
        return math.hypot(tag["goal_x_m"], tag["goal_y_m"])
    return None


class CliPlanner:
    """A command reads one JSON request on stdin and returns one JSON reply."""
    def __init__(self, command):
        self.command = command

    def __call__(self, request, timeout):
        completed = subprocess.run(self.command, input=json.dumps(request), text=True,
                                   capture_output=True, timeout=timeout, check=True)
        reply = json.loads(completed.stdout)
        if not isinstance(reply, dict):
            raise ValueError("planner reply must be an object")
        return reply


class CardRunner:
    def __init__(self, card, backend, log, planner=None, memory=None, condition="card+llm",
                 planner_timeout_s=30.0):
        self.card, self.backend, self.log, self.planner = card, backend, log, planner
        self.condition = condition
        # Wall-clock limit per planner reply. Sim task time does not advance while waiting.
        self.planner_timeout_s = float(planner_timeout_s)
        self.memory = dict(card.get("memory", {}), **(memory or {}))
        self.state = card["start"]
        self.visits, self.failures = Counter(), Counter()
        self.steps_without_progress = self.llm_failures = 0
        self.recent = []
        self.started = backend.now()
        self.deadline = self.started + card["budget"]["max_time_s"]
        self.last_progress = self.started
        self.steps = 0
        self.recoveries = 0
        self.agent_mode = condition == "llm-only"
        self.takeover = []

    def context(self, obs, prev=None):
        states = self.card["states"]
        return dict(obs=obs, prev={"goal_dist_m": distance(prev or obs)},
                    params=self.card.get("params", {}), memory=self.memory,
                    steps_without_progress=self.steps_without_progress,
                    state_visits_exceeded=self.visits[self.state] >= states[self.state].get("max_visits", 40),
                    llm_failures=self.llm_failures, state=self.state,
                    **{state: state for state in states}, DONE="DONE")

    def human(self, reason):
        self.backend.stop()
        self.log.interventions += 1
        self.log.write("intervention", decider="human", state=self.state, reason=reason)
        return "human_required"

    def transition(self, expression, context):
        target = expression if expression in self.card["states"] or expression == "DONE" else evaluate(expression, context)
        if target not in self.card["states"] and target != "DONE":
            raise ValueError(f"unknown state {target}")
        return target

    def run(self):
        outcome = "timeout"
        obs = {}
        try:
            obs = dict(self.backend.observe())
            obs.setdefault("last", {"status": "idle"})
            while self.steps < self.card["budget"]["max_steps"] and self.backend.now() < self.deadline:
                if self.state == "DONE":
                    outcome = "card_complete"
                    break
                context = self.context(obs)
                if obs.get("fell") or obs.get("last", {}).get("status") in ("fault", "estop", "fell"):
                    self.log.falls += int(bool(obs.get("fell")))
                    outcome = self.human("fall or runtime safety fault")
                    break
                if self.llm_failures >= 2 or any(evaluate(rule, context) for rule in self.card.get("human_when", [])):
                    outcome = self.human("card human guard")
                    break
                escalation = (self.recoveries >= self.card["budget"].get("max_recoveries", 2) or
                              self.backend.now()-self.last_progress >= 10 or
                              any(evaluate(rule, context) for rule in self.card.get("escalate_when", [])))
                self.agent_mode = self.agent_mode or escalation
                if self.agent_mode:
                    if self.condition == "card-only" or self.planner is None:
                        outcome = self.human("planner assistance required")
                        break
                    request = dict(card=self.card, state=self.state, observation=obs,
                                   memory=self.memory, recent=self.recent[-3:])
                    if self.condition == "llm-only":
                        params = self.card.get("params", {})
                        standoff = float(params.get("standoff_m", .2))
                        tolerance = float(params.get("arrive_tol_m", .05))
                        heading = math.degrees(float(params.get("face_tol_rad", math.radians(15))))
                        request = dict(task="Approach the target ArUco tag; stop with mouth-to-plane distance "
                                       f"{standoff-tolerance:.4g}–{standoff+tolerance:.4g} m, "
                                       f"trunk lateral error <=0.05 m, heading error <={heading:.4g} degrees, "
                                       "and speed <0.03 m/s for 2 seconds. No contact, fall or desk exit. "
                                       "Use one primitive per reply, or done=true to request independent scoring.",
                                       params=self.card.get("params", {}), observation=obs,
                                       recent=self.recent[-3:], remaining_s=self.deadline-self.backend.now(),
                                       primitives={"stand": {}, "home": {}, "stop": {},
                                                   "turn": {"angle": "signed radians"},
                                                   "walk": {"speed": "m/s, abs <=0.2", "duration": "seconds, 0..30"},
                                                   "look": {"yaw": "radians", "pitch": "radians"}},
                                       reply_format={"primitive": {"name": "stand", "args": {}}, "tokens": 0},
                                       completion_reply={"done": True, "tokens": 0})
                    try:
                        reply = self.planner(request, min(self.planner_timeout_s, self.deadline-self.backend.now()))
                        tokens = reply.get("tokens", 0)
                        if type(tokens) is not int or tokens < 0:
                            raise ValueError("invalid token count")
                        if "done" in reply:
                            if reply["done"] is not True or "primitive" in reply or "resume" in reply:
                                raise ValueError("invalid completion reply")
                            self.log.planner(request, reply, tokens)
                            self.log.write("planner_completion", independently_scored=False)
                            outcome = "planner_complete"
                            break
                        if "resume" in reply:
                            if self.condition == "llm-only" or reply["resume"] not in self.card["states"]:
                                raise ValueError("invalid resume")
                            self.log.planner(request, reply, tokens)
                            self.state = reply["resume"]
                            self.failures[self.state] = 0
                            self.visits[self.state] = 0
                            self.agent_mode = False
                            self.last_progress = self.backend.now()
                            self.steps_without_progress = self.llm_failures = 0
                            self.steps += 1
                            continue
                        action = reply["primitive"]
                        self.log.planner(request, reply, tokens)
                        decider = "llm"
                    except (ValueError, KeyError, OSError, subprocess.SubprocessError) as exc:
                        self.llm_failures += 1
                        self.steps += 1
                        self.log.calls += 1
                        self.log.write("planner_error", error=str(exc), state=self.state)
                        continue
                else:
                    definition = self.card["states"][self.state]
                    if "guard" in definition and not evaluate(definition["guard"], context):
                        self.log.write("guard_failure", state=self.state, observation=obs)
                        self.state = self.transition(definition["guard_fail"], context)
                        self.steps += 1
                        self.recoveries += 1
                        continue
                    try:
                        action = {"name": definition["action"]["name"],
                                  "args": {k: evaluate(v, context) for k, v in definition["action"].get("args", {}).items()}}
                    except (ValueError, KeyError, TypeError, ZeroDivisionError) as exc:
                        self.agent_mode = True
                        self.log.write("grounding_failure", state=self.state, error=str(exc), observation=obs)
                        continue
                    decider = "card"
                self.visits[self.state] += 1
                before = obs
                if self.backend.now() >= self.deadline:
                    break
                action_started = self.backend.now()
                result = self.backend.execute(action, timeout=self.deadline-self.backend.now())
                obs = dict(self.backend.observe())
                observed_status = obs.get("last", {}).get("status")
                if observed_status not in ("fell", "fault", "estop"):
                    obs["last"] = result
                self.steps += 1
                old_dist, new_dist = distance(before), distance(obs)
                if old_dist is not None and new_dist is not None and old_dist-new_dist > .005:
                    self.steps_without_progress = 0
                    self.last_progress = self.backend.now()
                else:
                    self.steps_without_progress += 1
                record = dict(state=self.state, decider=decider, primitive=action, result=result,
                              observation=obs, before=before, tokens=0)
                if self.log.mode == "sim":
                    record.update(sim_start_s=action_started-self.started,
                                  sim_end_s=self.backend.now()-self.started)
                self.log.write("turn", **record)
                self.recent.append(record)
                if (obs.get("fell") or result["status"] in ("fell", "fault", "estop")
                        or observed_status in ("fell", "fault", "estop")):
                    self.log.falls += int(bool(obs.get("fell") or result["status"] == "fell"))
                    outcome = self.human("safety fault after primitive")
                    break
                if decider == "llm":
                    self.takeover.append(record)
                    self.llm_failures = self.llm_failures+1 if result["status"] != "success" else 0
                    continue
                context = self.context(obs, before)
                try:
                    passed = result["status"] == "success" and bool(evaluate(definition["expect"], context))
                except (ValueError, KeyError, TypeError, ZeroDivisionError):
                    passed = False
                if passed:
                    self.failures[self.state] = 0
                    self.state = self.transition(definition["next"], context)
                    self.last_progress = self.backend.now()
                    self.steps_without_progress = 0
                else:
                    self.failures[self.state] += 1
                    self.recoveries += 1
                    self.state = self.transition(definition["on_fail"], context)
            if self.state == "DONE":
                outcome = "card_complete"
            if hasattr(self.backend, "score"):
                score = self.backend.score
                outcome = score.failure or ("success" if score.success else outcome)
            if outcome in ("card_complete", "success") and self.takeover:
                self.log.write("patch_candidate", turns=self.takeover, reviewed=False)
            return outcome
        except Exception as exc:
            outcome = "error"
            self.log.write("error", error=str(exc))
            raise
        finally:
            try:
                self.backend.stop()
            finally:
                self.log.finish(outcome, observation=obs, steps=self.steps,
                                notes="Card completion requires independent task scoring for benchmark success.",
                                **({"sim_time_s": self.backend.now()-self.started} if self.log.mode == "sim" else {}),
                                **(self.backend.score.metrics if hasattr(self.backend, "score") else {}))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("card", type=Path)
    parser.add_argument("--log", type=Path, required=True)
    parser.add_argument("--policy-id", required=True)
    parser.add_argument("--memory", type=Path)
    parser.add_argument("--planner", nargs="+")
    parser.add_argument("--condition", choices=["card-only", "card+llm", "llm-only"], default="card+llm")
    args = parser.parse_args()
    from real_primitives import RealPrimitives
    card = yaml.safe_load(args.card.read_text())
    memory = yaml.safe_load(args.memory.read_text()) if args.memory else None
    log = EpisodeLog(args.log, mode="real", policy_id=args.policy_id,
                     card_id=f"{card['card']}@{card['version']}", condition=args.condition, split="test")
    backend = RealPrimitives(card.get("params", {}))
    try:
        print(CardRunner(card, backend, log, CliPlanner(args.planner) if args.planner else None,
                         memory, args.condition).run())
    finally:
        backend.close()


if __name__ == "__main__":
    main()
