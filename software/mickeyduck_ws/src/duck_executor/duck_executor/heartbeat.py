"""Console liveness, measured on the Pi's monotonic clock."""

from secrets import token_hex

# Challenges at 25 Hz. Allow 120 ms for a round trip, leaving 80 ms for the
# next 50 Hz control tick, inference, publication and scheduler jitter.
CHALLENGE_PERIOD = 0.040
LEASE = 0.120


class ConsoleHeartbeat:
    def __init__(self):
        self.challenges = {}
        self.sessions = {}
        self.owner = None
        self.lost = False

    def challenge(self, now):
        self.check(now)
        self.challenges = {key: t for key, t in self.challenges.items() if now - t < LEASE}
        self.sessions = {s: t for s, t in self.sessions.items()
                         if s == self.owner or now - t < LEASE}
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
        self.sessions[session] = max(sent, self.sessions.get(session, sent))
        return True

    def fresh(self, session, challenge, now):
        sent = self.challenges.get(challenge)
        last = self.sessions.get(session)
        return (last is not None and sent is not None and
                now - last < LEASE and now - sent < LEASE)

    def bind(self, session, challenge, now):
        if self.owner is not None or not self.fresh(session, challenge, now):
            return False
        self.owner = session
        self.lost = False
        return True

    def check(self, now):
        if self.owner is not None and now - self.sessions[self.owner] >= LEASE:
            self.lost = True
        return not self.lost

    def release(self):
        self.owner = None
        self.lost = False
