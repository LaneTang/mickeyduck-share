"""Append-only Pi action history. Sequence numbers order committed entries."""

from datetime import datetime, timezone
from pathlib import Path
import sqlite3


class Ledger:
    def __init__(self, path):
        path = Path(path).expanduser()
        path.parent.mkdir(parents=True, exist_ok=True)
        self.db = sqlite3.connect(path)
        self.db.row_factory = sqlite3.Row
        self.db.execute("""CREATE TABLE IF NOT EXISTS entries (
            sequence INTEGER PRIMARY KEY,
            recorded_at_utc TEXT NOT NULL,
            event_id TEXT NOT NULL,
            agent TEXT NOT NULL,
            action TEXT NOT NULL,
            result TEXT NOT NULL,
            UNIQUE(agent, event_id)
        )""")

    def append(self, event_id, agent, action, result):
        for name, value, limit in (("event_id", event_id, 128), ("agent", agent, 128),
                                   ("action", action, 1024), ("result", result, 8192)):
            if not value.strip() or len(value) > limit:
                raise ValueError(f"{name} must be nonblank and at most {limit} characters")
        now = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
        with self.db:
            inserted = self.db.execute("""
                INSERT INTO entries (recorded_at_utc, event_id, agent, action, result)
                VALUES (?, ?, ?, ?, ?) ON CONFLICT(agent, event_id) DO NOTHING
            """, (now, event_id, agent, action, result)).rowcount
            row = self.db.execute("SELECT * FROM entries WHERE agent = ? AND event_id = ?",
                                  (agent, event_id)).fetchone()
            if (row["action"], row["result"]) != (action, result):
                raise ValueError("this agent already used that event_id for a different entry")
        return row, bool(inserted)

    def history(self, after, limit):
        if after > 2**63 - 1:
            return []
        return self.db.execute("SELECT * FROM entries WHERE sequence > ? ORDER BY sequence LIMIT ?",
                               (after, min(limit, 100))).fetchall()
