"""Summarize completed test episodes; incomplete and practice logs are excluded."""
import argparse
import collections
import json
import math
import statistics
from pathlib import Path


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
                         mean_time_s=statistics.mean(e["time_s"] for e in episodes),
                         llm_calls=sum(e["llm_calls"] for e in episodes),
                         tokens=sum(e["tokens"] for e in episodes),
                         interventions=sum(e["interventions"] for e in episodes),
                         falls=sum(e["falls"] for e in episodes)))
    return {"groups": rows, "excluded_incomplete_or_invalid": excluded}


def markdown(data):
    columns = ["Mode", "Condition", "Policy", "Trials", "Success %", "Mean seconds", "LLM calls", "Tokens", "Falls", "Interventions"]
    lines = ["| " + " | ".join(columns) + " |", "|" + "|".join(["---"]*len(columns)) + "|"]
    for row in data["groups"]:
        values = [row["mode"], row["condition"], row["policy_id"], row["episodes"],
                  round(row["success_pct"], 1), round(row["mean_time_s"], 2),
                  row["llm_calls"], row["tokens"], row["falls"], row["interventions"]]
        lines.append("| " + " | ".join(str(v).replace("|", "/").replace("\n", " ") for v in values) + " |")
    return "\n".join(lines)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path)
    parser.add_argument("--format", choices=["json", "markdown"], default="json")
    args = parser.parse_args()
    data = report(sorted(args.directory.glob("*.jsonl")))
    print(markdown(data) if args.format == "markdown" else json.dumps(data, indent=2))
