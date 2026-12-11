"""Persistent sim practice over a local JSON HTTP endpoint.

serve CHECKPOINT --port 8766 --out DIRECTORY starts a sim session.
step '{"name":"turn","args":{"angle":0.5}}' executes one primitive.
observe, finish, and reset are explicit commands. Test mode rejects reset.
"""
import argparse
import json
import urllib.request
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

from episode_log import EpisodeLog, clean
from task_layout import sample_layout


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=["serve", "step", "observe", "finish", "reset"])
    parser.add_argument("value", nargs="?")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--out", type=Path, default=Path("episodes"))
    parser.add_argument("--seed", type=int)
    parser.add_argument("--split", choices=["practice", "test"], default="practice")
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--extra-tether", action="store_true",
                        help="add wrapper cable force; leave off for environments with a tether")
    parser.add_argument("--task", default="Mjlab-Velocity-Flat-MickeyDuck-HD1910-tether-bench")
    args = parser.parse_args()
    if args.command != "serve":
        body = {"command": args.command, "value": json.loads(args.value) if args.value else None}
        req = urllib.request.Request(f"http://127.0.0.1:{args.port}", data=json.dumps(body).encode(),
                                     headers={"Content-Type": "application/json"})
        print(urllib.request.urlopen(req, timeout=120).read().decode())
        return
    if not args.value:
        parser.error("serve requires a checkpoint")
    if args.seed is None:
        args.seed = 0 if args.split == "practice" else 10000
    sample_layout(args.seed, args.split)
    from sim_backend import SimBackend, SimPrimitives
    sim = SimBackend(args.value, seed=args.seed, device=args.device, task=args.task,
                     continuous=True, tether=args.extra_tether)
    backend = SimPrimitives(sim, {"target_id": 1, "standoff_m": .2})
    args.out.mkdir(parents=True, exist_ok=True)
    episode = 0
    log = None

    def begin(seed):
        nonlocal log, episode
        layout = sample_layout(seed, args.split)
        observation = backend.reset(layout)
        log = EpisodeLog(args.out / f"{args.split}_{seed}_{episode}.jsonl", mode="sim",
                         policy_id=args.value, card_id=None, condition="llm-only",
                         split=args.split, seed=seed)
        log.write("layout", **layout)
        episode += 1
        return observation

    begin(args.seed)

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            nonlocal log
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 16384:
                    raise ValueError("request size")
                request = json.loads(self.rfile.read(length))
                command = request["command"]
                if command == "reset":
                    if args.split != "practice":
                        raise ValueError("reset disabled for test episodes")
                    if not log.finished:
                        log.finish("reset", sim_time_s=sim.t)
                    response = begin(args.seed + episode)
                elif command == "observe":
                    response = backend.observe()
                elif command == "step":
                    if log.finished:
                        raise ValueError("episode already finished")
                    if sim.t >= 60:
                        raise ValueError("episode time budget exhausted")
                    action = request["value"]
                    before = backend.observe()
                    action_started = sim.t
                    result = backend.execute(action, timeout=max(0, 60-sim.t))
                    response = backend.observe()
                    log.write("turn", state="practice", decider="llm", primitive=action,
                              before=before, result=result, observation=response, tokens=0,
                              sim_start_s=action_started, sim_end_s=sim.t)
                elif command == "finish":
                    backend.stop()
                    # Ground truth appears only in scoring output.
                    metrics = backend.score.metrics
                    outcome = backend.score.failure or ("success" if backend.score.success else "fail")
                    log.finish(outcome, **metrics, sim_time_s=sim.t, notes="Independent ground-truth task scoring.")
                    response = dict(metrics, outcome=outcome)
                else:
                    raise ValueError("unknown command")
                status = 200
            except Exception as exc:
                backend.stop()
                response, status = {"error": str(exc)}, 400
            data = json.dumps(clean(response), allow_nan=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

    server = HTTPServer(("127.0.0.1", args.port), Handler)
    try:
        server.serve_forever()
    finally:
        backend.stop()
        if not log.finished:
            log.finish("interrupted", sim_time_s=sim.t)
        server.server_close()
        sim.env.close()


if __name__ == "__main__":
    main()
