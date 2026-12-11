"""Summarize completed test episodes; incomplete and practice logs are excluded."""
import argparse
import collections
import json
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
            if start["episode_id"] != end["episode_id"]:
                raise ValueError("episode mismatch")
            if start["split"] != "test" or start["episode_id"] in seen:
                continue
            seen.add(start["episode_id"])
            groups[(start["mode"], start["condition"], start["policy_id"])].append(end)
        except (ValueError, KeyError, StopIteration):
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


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    print(json.dumps(report(sorted(args.directory.glob("*.jsonl"))), indent=2))
