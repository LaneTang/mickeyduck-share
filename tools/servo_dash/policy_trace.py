"""Bounded memory-only bench traces; no disk or network work in the policy loop."""
import copy
import threading
import time
import uuid
from collections import deque


class PolicyTrace:
    def __init__(self, capacity=3000):
        self.capacity = capacity
        self.records = deque(maxlen=capacity)
        self.lock = threading.Lock()
        self.metadata = {}
        self.sequence = 0

    def begin(self, **metadata):
        with self.lock:
            self.records.clear()
            self.sequence = 0
            self.metadata = dict(run_id=uuid.uuid4().hex, started_wall_s=time.time(), **metadata)

    def append(self, kind, **fields):
        with self.lock:
            self.sequence += 1
            self.records.append(dict(sequence=self.sequence, type=kind,
                                     recorded_mono_s=time.perf_counter(), **fields))

    def snapshot(self):
        with self.lock:
            result = dict(schema_version=1, metadata=dict(self.metadata), capacity=self.capacity,
                          total_records=self.sequence, dropped_records=max(0, self.sequence-len(self.records)),
                          records=list(self.records))
        # Copy outside the lock so HTTP serialization cannot hold the control loop.
        return copy.deepcopy(result)
