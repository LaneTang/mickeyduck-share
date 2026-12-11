import argparse
import json
import os
import select
import sys
import time
from uuid import uuid4

import rclpy
from rclpy.node import Node
from duck_agent_channel.msg import ActionLog, Entry
from duck_agent_channel.srv import Append, History


def call(node, client, request):
    if not client.wait_for_service(timeout_sec=5.0):
        raise RuntimeError(f"{client.srv_name} unavailable")
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    if not future.done():
        raise RuntimeError(f"timed out waiting for {client.srv_name}")
    return future.result()


def show(entry):
    print(json.dumps(dict(sequence=entry.sequence, recorded_at_utc=entry.recorded_at_utc,
                          agent=entry.log.agent, action=entry.log.action, result=entry.log.result,
                          event_id=entry.log.event_id), ensure_ascii=False), flush=True)


def read(node, after, follow):
    client = node.create_client(History, "/agent_channel/history")
    latest = after

    def notice(entry):
        nonlocal latest
        latest = max(latest, entry.sequence)

    if follow:
        node.create_subscription(Entry, "/agent_channel/events", notice, 100)
    watch_input = follow and os.environ.get("AGENT_CHANNEL_WATCH_STDIN") == "1"
    while rclpy.ok():
        if watch_input and select.select([sys.stdin], [], [], 0)[0] and not os.read(0, 1):
            return
        page = call(node, client, History.Request(after_sequence=after, limit=100)).entries
        for entry in page:
            show(entry)
            after = entry.sequence
        if len(page) == 100:
            continue
        if not follow:
            return
        # A notification wakes the reader immediately. Also recover a lost
        # notification if the server restarted between commit and publish.
        deadline = time.monotonic() + 5.
        while rclpy.ok() and latest <= after and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=max(0., deadline - time.monotonic()))


def main():
    parser = argparse.ArgumentParser(description="Post or read completed MickeyDuck agent actions")
    commands = parser.add_subparsers(dest="command", required=True)
    post = commands.add_parser("post")
    for flag in ("agent", "action", "result"):
        post.add_argument("--" + flag, required=True)
    post.add_argument("--id", help="stable ID for retrying a previous post")
    for operation in ("history", "follow"):
        commands.add_parser(operation).add_argument("--after", type=int, default=0,
                                                     help="last sequence already seen")
    args = parser.parse_args()
    if not 0 <= getattr(args, "after", 0) < 2**64:
        parser.error("--after must be an unsigned 64-bit integer")
    rclpy.init(args=[])
    node = Node("agent_channel_client_" + uuid4().hex)
    try:
        if args.command == "post":
            event_id = str(uuid4()) if args.id is None else args.id
            print(f"event_id={event_id}", file=sys.stderr, flush=True)
            log = ActionLog(event_id=event_id, agent=args.agent, action=args.action, result=args.result)
            response = call(node, node.create_client(Append, "/agent_channel/append"),
                            Append.Request(log=log))
            if response.error:
                raise RuntimeError(response.error)
            print(json.dumps(dict(sequence=response.sequence, event_id=event_id)))
        else:
            read(node, args.after, args.command == "follow")
    except KeyboardInterrupt:
        pass
    except RuntimeError as exc:
        raise SystemExit(str(exc)) from exc
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
