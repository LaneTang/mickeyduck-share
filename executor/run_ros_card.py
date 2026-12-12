"""Run a task card on the real duck through the ROS primitive library (RealPrimitives -> /primitive).

Like card_runner.main, but: tag grounding is camera-frame only (dashboard_backend.CamTag; the Pi image has
no MuJoCo for head kinematics), the planner is the mailbox (planner_reply.py) with a long timeout, and
card budgets come from the card. Run inside the sourced hardware container on the Pi.
"""
import argparse
import sys
import time
from pathlib import Path

import cv2
import yaml

from card_runner import CardRunner, CliPlanner
from dashboard_backend import CamTag
from episode_log import EpisodeLog


class CamGrounding:
    """RealPrimitives grounding interface: tag(image_rgb, timestamp, positions, names) -> obs.tag."""
    def __init__(self, cam):
        self.cam = cam

    def tag(self, image, timestamp, positions, names):
        if image is None:
            return {"seen": False, "fresh": False}
        ok, jpeg = cv2.imencode(".jpg", cv2.cvtColor(image, cv2.COLOR_RGB2BGR))
        result = self.cam(jpeg.tobytes())
        result["image_t"] = timestamp
        return result


def main():
    p = argparse.ArgumentParser()
    p.add_argument("card", type=Path)
    p.add_argument("--log", type=Path, required=True)
    p.add_argument("--policy-id", required=True)
    p.add_argument("--mailbox", required=True)
    p.add_argument("--planner-timeout", type=float, default=300)
    p.add_argument("--tag-id", type=int, default=1)
    p.add_argument("--cam-rot", type=int, default=0, choices=[0, 90, 180, 270])
    p.add_argument("--marker-size", type=float)
    p.add_argument("--frames", type=Path)
    a = p.parse_args()
    card = yaml.safe_load(a.card.read_text())
    if a.frames:
        a.frames.mkdir(parents=True, exist_ok=True)
    cam = CamTag(a.tag_id, card.get("params", {}).get("standoff_m", 0.2), a.cam_rot, a.frames, a.marker_size)
    from real_primitives import RealPrimitives
    backend = RealPrimitives(card.get("params", {}), grounding=CamGrounding(cam))
    log = EpisodeLog(a.log, mode="real", policy_id=a.policy_id, card_id=f"{card['card']}@{card['version']}",
                     condition="card+llm", split="test")
    planner = CliPlanner([sys.executable, str(Path(__file__).with_name("planner_reply.py")), a.mailbox,
                          "--timeout", str(a.planner_timeout)])
    try:
        time.sleep(1.0)  # heartbeat confirmation and first sensor samples
        print(CardRunner(card, backend, log, planner, condition="card+llm",
                         planner_timeout_s=a.planner_timeout).run(), flush=True)
    finally:
        backend.close()


if __name__ == "__main__":
    main()
