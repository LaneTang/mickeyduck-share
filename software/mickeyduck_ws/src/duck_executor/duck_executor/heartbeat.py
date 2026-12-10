"""Console liveness, measured on the Pi's monotonic clock."""

from dataclasses import dataclass
from secrets import token_hex

# Allow for the next 20 ms control tick plus inference and scheduler jitter.
CHALLENGE_PERIOD = 0.020
LEASE = 0.150
# ROS action discovery may delay the first goal on a connection. A queued goal
# can only be accepted during the same uninterrupted heartbeat session.
GOAL_WINDOW = 1.0


@dataclass
class Session:
    first: float
    last: float

    @property
    def expires_at(self):
        return self.last + LEASE


class ConsoleHeartbeat:
    def __init__(self):
        self.challenges = {}
        self.sessions = {}
        self.owner = None
        self.lost = False

    def challenge(self, now):
        self.check(now)
        self.challenges = {key: t for key, t in self.challenges.items() if now - t < GOAL_WINDOW}
        self.sessions = {s: t for s, t in self.sessions.items()
                         if s == self.owner or now - t.last < LEASE}
        key = token_hex(16)
        self.challenges[key] = now
        return key

    def reply(self, session, challenge, now):
        # Latch expired motion even if an echo arrives between control ticks.
        self.check(now)
        sent = self.challenges.get(challenge)
        if session == self.owner and self.lost:
            return False
        if len(session) != 32 or sent is None or now - sent >= LEASE:
            return False
        history = self.sessions.get(session)
        if history is None or now - history.last >= LEASE:
            self.sessions[session] = Session(first=sent, last=sent)
        else:
            history.last = max(sent, history.last)
        return True

    def fresh(self, session, challenge, now):
        sent = self.challenges.get(challenge)
        history = self.sessions.get(session)
        return (history is not None and sent is not None and sent >= history.first and
                now - history.last < LEASE and now - sent < GOAL_WINDOW)

    def bind(self, session, challenge, now):
        if self.owner is not None or not self.fresh(session, challenge, now):
            return False
        self.owner = session
        self.lost = False
        return True

    def check(self, now):
        if self.owner is not None and now - self.sessions[self.owner].last >= LEASE:
            self.lost = True
        return not self.lost

    def release(self):
        self.owner = None
        self.lost = False
