"""Durable, versioned records shared by sim and real task episodes."""
import json
import math
import os
import time
import uuid
from pathlib import Path


def clean(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {str(k): clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean(v) for v in value]
    return value


class EpisodeLog:
    def __init__(self, path, *, mode, policy_id, card_id, condition, split, seed=None):
        if mode not in ("sim", "real") or split not in ("practice", "test"):
            raise ValueError("invalid mode or split")
        self.stream = Path(path).open("x", encoding="utf-8")
        self.started = time.monotonic()
        self.episode_id = uuid.uuid4().hex
        self.finished = False
        self.mode, self.card_id = mode, card_id
        self.calls = self.tokens = self.interventions = self.falls = 0
        self.write("start", mode=mode, policy_id=policy_id, card_id=card_id,
                   condition=condition, split=split, seed=seed)

    def write(self, kind, **fields):
        if self.finished:
            raise RuntimeError("episode already finished")
        record = clean(dict(schema_version=1, type=kind, episode_id=self.episode_id,
                            t=time.monotonic()-self.started, **fields))
        record.setdefault("mode", self.mode)
        record.setdefault("card_id", self.card_id)
        self.stream.write(json.dumps(record, allow_nan=False) + "\n")
        self.stream.flush()
        os.fsync(self.stream.fileno())

    def planner(self, request, response, tokens=0):
        self.calls += 1
        self.tokens += tokens
        self.write("planner", request=request, response=response, tokens=tokens)

    def finish(self, outcome, **fields):
        self.write("episode", outcome=outcome, time_s=time.monotonic()-self.started,
                   llm_calls=self.calls, tokens=self.tokens, interventions=self.interventions,
                   falls=self.falls, **fields)
        self.finished = True
        self.stream.close()
