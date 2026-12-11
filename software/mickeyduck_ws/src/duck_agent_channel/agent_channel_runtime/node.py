from pathlib import Path
import sqlite3

import rclpy
from rclpy.node import Node
from duck_agent_channel.msg import ActionLog, Entry
from duck_agent_channel.srv import Append, History
from agent_channel_runtime.ledger import Ledger


def entry_message(row):
    log = ActionLog(event_id=row["event_id"], agent=row["agent"],
                    action=row["action"], result=row["result"])
    return Entry(sequence=row["sequence"], recorded_at_utc=row["recorded_at_utc"], log=log)


class AgentChannel(Node):
    def __init__(self):
        super().__init__("agent_channel")
        default = Path.home() / ".local/share/mickeyduck/agent_channel.sqlite3"
        self.ledger = Ledger(self.declare_parameter("database", str(default)).value)
        self.events = self.create_publisher(Entry, "/agent_channel/events", 100)
        self.create_subscription(ActionLog, "/agent_channel/log", self.receive, 100)
        self.create_service(Append, "/agent_channel/append", self.append)
        self.create_service(History, "/agent_channel/history", self.history)

    def record(self, log):
        row, inserted = self.ledger.append(log.event_id, log.agent, log.action, log.result)
        if inserted:
            self.events.publish(entry_message(row))
        return row["sequence"]

    def receive(self, log):
        try:
            self.record(log)
        except (ValueError, sqlite3.Error) as exc:
            self.get_logger().error(f"Could not record action: {exc}")

    def append(self, request, response):
        try:
            response.sequence = self.record(request.log)
        except (ValueError, sqlite3.Error) as exc:
            response.error = str(exc)
        return response

    def history(self, request, response):
        rows = self.ledger.history(request.after_sequence, request.limit)
        response.entries = [entry_message(row) for row in rows]
        return response


def main():
    rclpy.init()
    node = AgentChannel()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.ledger.db.close()
        node.destroy_node()
        rclpy.try_shutdown()
