"""Run one task card on the real duck through the Pi dashboard policy API.

Preflight (per run): pose HOME, sane settings, 1.5 s shadow; start live only if tilt < 15 deg and
max_action < 0.5. Then CardRunner with the mailbox planner. Afterwards: zero command, policy stop.
Only run with the owner present and their go-ahead for this run.
"""
import argparse
import json
import sys
import time
from pathlib import Path

import yaml

from card_runner import CardRunner, CliPlanner
from dashboard_backend import CamTag, DashboardBackend
from episode_log import EpisodeLog

SETTINGS = dict(max_speed_dps=200, smooth=0.5, max_accel_dps2=2000, deadband_deg=0.5, action_scale=1.0, blend_s=2.0)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("card", type=Path)
    p.add_argument("--log", type=Path, required=True)
    p.add_argument("--trace", type=Path, required=True)
    p.add_argument("--policy-id", required=True)
    p.add_argument("--mailbox", default="/tmp/duck-planner")
    p.add_argument("--planner-timeout", type=float, default=300)
    p.add_argument("--settings", type=json.loads, default={})
    p.add_argument("--tag-id", type=int)
    p.add_argument("--cam-rot", type=int, default=0, choices=[0, 90, 180, 270])
    p.add_argument("--marker-size", type=float, help="tag black-square side (m); default from aruco_config")
    p.add_argument("--frames", type=Path, help="directory for camera frames seen by the planner")
    a = p.parse_args()
    trace = a.trace.open("x")
    card = yaml.safe_load(a.card.read_text())
    tag = None
    if a.tag_id is not None:
        if a.frames:
            a.frames.mkdir(parents=True, exist_ok=True)
        tag = CamTag(a.tag_id, card.get("params", {}).get("standoff_m", 0.2), a.cam_rot, a.frames, a.marker_size)
    hw = DashboardBackend(trace=trace, tag=tag)
    say = lambda *m: print(*m, file=sys.stderr, flush=True)  # noqa: E731
    st = hw._call("/api/policy/status")
    if st["mode"] != "idle":
        sys.exit(f"policy not idle ({st['mode']}); refusing")
    say("model", st["model"]["path"])
    say(hw._call("/api/pose/go", {"name": "policy_home", "seconds": 3}, timeout=10))
    time.sleep(3.5)
    say(hw._call("/api/policy/settings", {**SETTINGS, **a.settings})["msg"])
    say(hw._call("/api/policy/start", {"mode": "shadow"})["msg"])
    time.sleep(1.5)
    s = hw.status()
    hw._call("/api/policy/stop", {})
    say("shadow check", s)
    if s["fault"] or (s["tilt_deg"] or 99) >= 15 or (s["max_action"] or 9) >= 0.5:
        sys.exit("shadow check failed: not starting live")
    log = EpisodeLog(a.log, mode="real", policy_id=a.policy_id, card_id=f"{card['card']}@{card['version']}",
                     condition="card+llm", split="test")
    planner = CliPlanner([sys.executable, str(Path(__file__).with_name("planner_reply.py")), a.mailbox,
                          "--timeout", str(a.planner_timeout)])
    say(hw._call("/api/policy/start", {"mode": "live"})["msg"])
    try:
        t_end = time.time() + SETTINGS["blend_s"] + 1.0
        while time.time() < t_end:  # fade-in, standing
            hw.cmd(0, 0, 0)
            hw.status()
            time.sleep(0.1)
        outcome = CardRunner(card, hw, log, planner, condition="card+llm",
                             planner_timeout_s=a.planner_timeout).run()
        print(outcome)
    finally:
        hw.stop()
        try:
            say(hw._call("/api/policy/stop", {}))
        finally:
            say("final", hw.status())
            trace.close()


if __name__ == "__main__":
    main()
