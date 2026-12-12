"""Create a reviewable card candidate from at least three scored practice successes."""
import argparse
import copy
import json
import math
import statistics
from pathlib import Path

import yaml


def compile_candidate(template, paths):
    successes = []
    ids = set()
    policies = set()
    walk_ratios, turn_ratios = [], []
    for path in paths:
        records = [json.loads(line) for line in path.read_text().splitlines()]
        start = next(r for r in records if r["type"] == "start")
        end = next(r for r in records if r["type"] == "episode")
        if start["split"] != "practice" or end["outcome"] != "success" or start["episode_id"] in ids:
            continue
        if any(r.get("episode_id") != start["episode_id"] for r in records):
            raise ValueError("mixed episode IDs")
        policies.add(start["policy_id"])
        ids.add(start["episode_id"])
        successes.append(str(path))
        for row in records:
            if row["type"] != "turn" or row["result"]["status"] != "success":
                continue
            action = row["primitive"]
            if action["name"] == "turn":
                command = action.get("args", {}).get("angle", 0)
                actual = row["result"].get("delta_yaw_rad")
                if abs(command) > .05 and actual is not None and 0 < actual/command < 3:
                    turn_ratios.append(actual/command)
            if action["name"] == "walk":
                before, after = row.get("before", {}).get("tag", {}), row["observation"].get("tag", {})
                command = action["args"].get("speed", 0)*action["args"].get("duration", 0)
                if command > 0 and before.get("seen") and after.get("seen"):
                    progress = math.hypot(before["goal_x_m"], before["goal_y_m"])-math.hypot(after["goal_x_m"], after["goal_y_m"])
                    if 0 < progress/command < 3:
                        walk_ratios.append(progress/command)
    if len(successes) < 3:
        raise ValueError("three distinct independently scored practice successes are required")
    if len(policies) != 1:
        raise ValueError("practice episodes must use one policy")
    candidate = copy.deepcopy(template)
    candidate["policy_id"] = next(iter(policies))
    candidate["version"] = int(template["version"]) + 1
    candidate["reviewed"] = False
    candidate["practice_evidence"] = {"episodes": successes, "walk_samples": len(walk_ratios),
                                     "turn_samples": len(turn_ratios),
                                     "note": "Progress ratios are perception estimates; review before deployment."}
    memory = candidate.setdefault("memory", {})
    if walk_ratios:
        memory["k_walk"] = statistics.median(walk_ratios)
    if turn_ratios:
        memory["k_turn"] = statistics.median(turn_ratios)
    return candidate


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("template", type=Path)
    parser.add_argument("episodes", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    result = compile_candidate(yaml.safe_load(args.template.read_text()), sorted(args.episodes.glob("*.jsonl")))
    with args.output.open("x") as output:
        yaml.safe_dump(result, output, sort_keys=False)
