"""Summarize completed test episodes; incomplete and practice logs are excluded."""
import argparse
import collections
import json
import math
import statistics
from pathlib import Path


def median_or_none(values):
    values = list(values)
    return statistics.median(values) if values else None


def report(paths):
    groups = collections.defaultdict(list)
    excluded = []
    seen = set()
    for path in paths:
        try:
            records = [json.loads(line) for line in path.read_text().splitlines()]
            start = next(r for r in records if r["type"] == "start")
            end = next(r for r in records if r["type"] == "episode")
            if sum(r["type"] == "start" for r in records) != 1 or sum(r["type"] == "episode" for r in records) != 1:
                raise ValueError("expected one start and one summary")
            if any(r["episode_id"] != start["episode_id"] for r in records):
                raise ValueError("mixed episode records")
            if start["episode_id"] != end["episode_id"]:
                raise ValueError("episode mismatch")
            if start["split"] != "test" or start["episode_id"] in seen:
                continue
            for field in ("time_s", "llm_calls", "tokens", "interventions", "falls"):
                value = end[field]
                if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                    raise ValueError("invalid summary metric")
            for field in ("final_range_m", "final_lateral_m", "final_heading_rad"):
                value = end.get(field)
                if value is not None and (type(value) not in (int, float) or not math.isfinite(value)):
                    raise ValueError("invalid final-error metric")
            sim_time = end.get("sim_time_s")
            if sim_time is not None and (type(sim_time) not in (int, float) or not math.isfinite(sim_time) or sim_time < 0):
                raise ValueError("invalid simulation time")
            if not all(isinstance(start[key], str) for key in ("mode", "condition", "policy_id")):
                raise ValueError("invalid grouping fields")
            seen.add(start["episode_id"])
            groups[(start["mode"], start["condition"], start["policy_id"])].append(end)
        except (ValueError, KeyError, StopIteration, TypeError):
            excluded.append(str(path))
    rows = []
    for key, episodes in sorted(groups.items()):
        rows.append(dict(mode=key[0], condition=key[1], policy_id=key[2], episodes=len(episodes),
                         success_pct=100*sum(e["outcome"] == "success" for e in episodes)/len(episodes),
                         card_complete=sum(e["outcome"] == "card_complete" for e in episodes),
                         planner_complete=sum(e["outcome"] == "planner_complete" for e in episodes),
                         mean_time_s=statistics.mean(e["time_s"] for e in episodes),
                         llm_calls=sum(e["llm_calls"] for e in episodes),
                         tokens=sum(e["tokens"] for e in episodes),
                         interventions=sum(e["interventions"] for e in episodes),
                         falls=sum(e["falls"] for e in episodes)))
        row = rows[-1]
        for metric in ("llm_calls", "tokens", "falls", "interventions"):
            row["mean_" + metric] = row[metric]/len(episodes)
        successes = [e for e in episodes if e["outcome"] == "success"]
        row["median_success_time_s"] = median_or_none(e["time_s"] for e in successes)
        row["success_time_samples"] = len(successes)
        sim_times = [e["sim_time_s"] for e in episodes if e.get("sim_time_s") is not None]
        success_sim_times = [e["sim_time_s"] for e in successes if e.get("sim_time_s") is not None]
        row["mean_sim_time_s"] = statistics.mean(sim_times) if sim_times else None
        row["sim_time_samples"] = len(sim_times)
        row["median_success_sim_time_s"] = median_or_none(success_sim_times)
        row["success_sim_time_samples"] = len(success_sim_times)
        for source, metric, target in (
                ("final_range_m", "plane_distance_error_m", .2),
                ("final_lateral_m", "lateral_error_m", 0.),
                ("final_heading_rad", "heading_error_rad", 0.)):
            values = [abs(e[source]-target) for e in episodes if e.get(source) is not None]
            row["median_final_" + metric] = median_or_none(values)
            row["final_" + metric + "_samples"] = len(values)
    return {"groups": rows, "excluded_incomplete_or_invalid": excluded}


def markdown(data):
    fields = [("Mode", "mode"), ("Condition", "condition"), ("Policy", "policy_id"),
              ("Trials", "episodes"), ("Success %", "success_pct"), ("Mean wall seconds", "mean_time_s"),
              ("Median success wall seconds", "median_success_time_s"),
              ("Mean sim seconds", "mean_sim_time_s"), ("Sim time samples", "sim_time_samples"),
              ("Median success sim seconds", "median_success_sim_time_s")]
    for label, key in (("LLM calls", "llm_calls"), ("Tokens", "tokens"),
                       ("Falls", "falls"), ("Interventions", "interventions")):
        fields.extend([(label + " total", key), (label + "/episode", "mean_" + key)])
    for label, key in (("Plane error m", "plane_distance_error_m"),
                       ("Lateral error m", "lateral_error_m"), ("Heading error rad", "heading_error_rad")):
        fields.extend([("Median " + label, "median_final_" + key),
                       (label + " samples", "final_" + key + "_samples")])
    lines = ["| " + " | ".join(label for label, _ in fields) + " |",
             "|" + "|".join(["---"]*len(fields)) + "|"]
    for row in data["groups"]:
        values = [row[key] for _, key in fields]
        values = ["—" if v is None else round(v, 4) if isinstance(v, float) else v for v in values]
        lines.append("| " + " | ".join(str(v).replace("|", "/").replace("\n", " ") for v in values) + " |")
    return "\n".join(lines)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path)
    parser.add_argument("--format", choices=["json", "markdown"], default="json")
    args = parser.parse_args()
    data = report(sorted(args.directory.glob("*.jsonl")))
    print(markdown(data) if args.format == "markdown" else json.dumps(data, indent=2))
