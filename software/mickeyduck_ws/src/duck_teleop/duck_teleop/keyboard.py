# /// script
# requires-python = ">=3.10"
# dependencies = ["websocket-client>=1.8,<2"]
# ///
"""Laptop keyboard console over the same SSH-forwarded rosbridge as the website."""

import json
import shlex
import sys
import threading
import time
from uuid import uuid4

import websocket

FIELDS = {
    "stand": (), "walk": (("speed", float), ("duration", float)), "turn": (("angle", float),),
    "look": (("yaw", float), ("pitch", float)), "nod": (("times", int),),
    "home": (), "joint": (("name", str), ("angle", float)), "relax": (),
}


class Keyboard:
    def __init__(self):
        self.session = uuid4().hex
        self.challenge = ""
        self.sent = {}
        self.confirmed = -float("inf")
        self.goal = None
        self.lock = threading.RLock()
        self.ready = threading.Event()
        self.socket = websocket.WebSocketApp("ws://127.0.0.1:9090", on_open=self.open,
                                             on_message=self.receive, on_close=self.close)

    def send(self, **packet):
        self.socket.send(json.dumps(packet, allow_nan=False))

    def open(self, _):
        self.send(op="advertise", topic="/console/heartbeat", type="std_msgs/msg/String")
        for topic in ("/console/challenge", "/console/heartbeat_ack"):
            self.send(op="subscribe", topic=topic, type="std_msgs/msg/String", queue_length=1)
        self.ready.set()

    def close(self, *_):
        with self.lock:
            self.confirmed = -float("inf")
        print("Disconnected. Reopen the client after restoring the tunnel.", file=sys.stderr)

    def receive(self, _, packet):
        msg = json.loads(packet)
        with self.lock:
            if msg.get("topic") == "/console/challenge":
                now = time.monotonic()
                self.challenge = msg["msg"]["data"]
                self.sent = {k:t for k,t in self.sent.items() if now-t < 0.150}
                self.sent[self.challenge] = now
                self.send(op="publish", topic="/console/heartbeat",
                          msg={"data": self.session+"/"+self.challenge})
            elif msg.get("topic") == "/console/heartbeat_ack":
                owner, _, token = msg["msg"]["data"].partition("/")
                if owner == self.session and token in self.sent:
                    self.confirmed = max(self.confirmed, self.sent[token])
            elif msg["op"] == "action_result" and msg.get("id") == self.goal:
                print(msg.get("values", msg), flush=True)
                self.goal = None
            elif msg["op"] in ("service_response", "status"):
                print(msg, flush=True)
                if msg.get("id") == self.goal and msg.get("level") == "error":
                    self.goal = None

    def command(self, line):
        parts = shlex.split(line)
        if not parts:
            return
        name, *values = parts
        with self.lock:
            if name in ("estop", "!"):
                self.send(op="call_service", service="/estop", id=uuid4().hex, args={})
            elif name == "stop" and self.goal:
                self.send(op="cancel_action_goal", action="/primitive", id=self.goal)
            elif name in FIELDS:
                if self.goal or time.monotonic()-self.confirmed >= 0.15:
                    raise ValueError("busy or waiting for Pi heartbeat")
                args = {key: convert(value) for (key, convert), value in zip(FIELDS[name], values, strict=True)}
                goal = uuid4().hex
                self.send(op="send_action_goal", id=goal, action="/primitive",
                          action_type="duck_interfaces/action/Primitive",
                          args={"name": name, "args_json": json.dumps(args, allow_nan=False),
                                "challenge": self.challenge, "console_session": self.session})
                self.goal = goal
            else:
                raise ValueError("unknown command or no goal to stop")


def main():
    client = Keyboard()
    worker = threading.Thread(target=client.socket.run_forever, daemon=True)
    worker.start()
    try:
        if not client.ready.wait(3):
            raise SystemExit("rosbridge unavailable on the loopback SSH tunnel")
        print("stand | walk SPEED SECONDS | turn RAD | look YAW PITCH | nod COUNT | home | "
              "joint NAME RAD | relax | stop | ! (e-stop) | quit", flush=True)
        for line in sys.stdin:
            if line.strip() == "quit" or not worker.is_alive():
                break
            try:
                client.command(line)
            except (ValueError, websocket.WebSocketException) as exc:
                print(exc, file=sys.stderr)
    finally:
        client.socket.close()
        worker.join(2)


if __name__ == "__main__":
    main()
