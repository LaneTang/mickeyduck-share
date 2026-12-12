"""Run matched held-out seeds across task-card/planner conditions, never hardware."""
import argparse
import copy
import json
from contextlib import contextmanager
from pathlib import Path

import yaml

from bench_report import report
from card_runner import CardRunner, CliPlanner
from episode_log import EpisodeLog

CONDITIONS = ("card-only", "card+llm", "llm-only")


def run_batch(card, seeds, conditions, output, policy_id, backend_factory, planner=None,
              planner_timeout_s=30.0):
    from task_layout import sample_layout
    seeds, conditions = list(seeds), list(conditions)
    if not seeds or len(set(seeds)) != len(seeds):
        raise ValueError("need distinct test seeds")
    if not conditions or len(set(conditions)) != len(conditions) or any(c not in CONDITIONS for c in conditions):
        raise ValueError("invalid benchmark conditions")
    if any(c != "card-only" for c in conditions) and planner is None:
        raise ValueError("planner command required for planner conditions")
    layouts = [sample_layout(seed, "test") for seed in seeds]
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    (output/"run.json").write_text(json.dumps(dict(policy_id=policy_id, seeds=seeds,
        conditions=conditions, card=card, layout_source="task_layout.sample_layout", split="test"), indent=2))
    paths = []
    for layout in layouts:
        for condition in conditions:
            path = output/f"{layout['seed']}_{condition}.jsonl"
            def new_log():
                return EpisodeLog(path, mode="sim", policy_id=policy_id,
                                  card_id=f"{card['card']}@{card['version']}",
                                  condition=condition, split="test", seed=layout["seed"])
            log = None
            paths.append(path)
            try:
                with backend_factory(layout["seed"]) as backend:
                    backend.reset(copy.deepcopy(layout))
                    # Loading a checkpoint and resetting physics is setup, not task time.
                    log = new_log()
                    log.write("layout", **layout)
                    CardRunner(copy.deepcopy(card), backend, log, planner=planner, condition=condition,
                               planner_timeout_s=planner_timeout_s).run()
            except Exception as exc:
                if log is None:
                    log = new_log()
                if not log.finished:
                    log.write("error", error=str(exc))
                    log.finish("error")
            except BaseException:
                if log is None:
                    log = new_log()
                if not log.finished:
                    log.finish("interrupted")
                raise
    result = report(paths)
    (output/"report.json").write_text(json.dumps(result, indent=2))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkpoint", type=Path)
    parser.add_argument("--card", type=Path, default=Path(__file__).resolve().parents[1]/"cards/desk_aruco.yaml")
    parser.add_argument("--out", type=Path, required=True, help="new output directory; existing paths are rejected")
    parser.add_argument("--n", type=int, default=50)
    parser.add_argument("--seed-start", type=int, default=10000)
    parser.add_argument("--conditions", nargs="+", choices=CONDITIONS, default=list(CONDITIONS))
    parser.add_argument("--planner", nargs=argparse.REMAINDER,
                        help="JSON stdin/stdout planner command; must be last, its own flags pass through")
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--task", default="Mjlab-Velocity-Flat-MickeyDuck-HD1910-tether-bench")
    parser.add_argument("--max-steps", type=int, help="override only for a labelled smoke run")
    parser.add_argument("--planner-timeout", type=float, default=30.0,
                        help="wall seconds per planner reply (mailbox agents need more; sim time is paused)")
    args = parser.parse_args()
    if args.planner_timeout <= 0:
        parser.error("planner-timeout must be positive")
    if args.n < 1 or args.seed_start < 10000:
        parser.error("positive N and held-out seed-start >=10000 required")
    if any(c != "card-only" for c in args.conditions) and not args.planner:
        parser.error("--planner required for planner conditions")
    card = yaml.safe_load(args.card.read_text())
    if args.max_steps is not None:
        if args.max_steps < 1:
            parser.error("max-steps must be positive")
        card["budget"]["max_steps"] = args.max_steps
    from sim_backend import SimBackend, SimPrimitives

    @contextmanager
    def make_backend(seed):
        sim = SimBackend(str(args.checkpoint), seed=seed, device=args.device, task=args.task,
                         continuous=True, tether=False)
        try:
            yield SimPrimitives(sim, card.get("params", {}))
        finally:
            sim.renderer.close()
            sim.env.close()

    result = run_batch(card, range(args.seed_start, args.seed_start+args.n), args.conditions,
                       args.out, str(args.checkpoint.resolve()), make_backend,
                       CliPlanner(args.planner) if args.planner else None, args.planner_timeout)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
