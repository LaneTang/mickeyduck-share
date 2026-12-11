"""Three Feetech boards in policy joint order. Only the controller owns these objects."""

import math
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack

import numpy as np
import yaml
from duck_core.adapters.fake_bus import FakeServoBus
from duck_core.adapters.feetech import protocol as wire
from duck_core.adapters.feetech.bus import BAUD, FeetechBus
from duck_core.adapters.feetech.calibration import ServoCalibration
from duck_core.joint_map import JOINTS

NAMES = tuple(j.name for j in JOINTS)


class Calibration:
    def __init__(self, config, fake):
        joints = yaml.safe_load((config / "joints.yaml").read_text())
        limits = yaml.safe_load((config / "limits.yaml").read_text())["range_counts"]
        self.ports = joints["ports"]
        self.ids, self.by_board, self.axes = [], {}, []
        lower, upper = [], []
        for i, joint in enumerate(JOINTS):
            name = joint.name
            row = joints["joints"][name]
            sid, board = row["servo_id"], row["board"]
            expected_board = {"left": "L", "right": "R", "neck": "U"}[joint.bus]
            if sid != joint.servo_id or board != expected_board or sid in self.ids or board not in self.ports:
                raise ValueError(f"inconsistent board or servo ID for {name}")
            self.ids.append(sid)
            self.by_board.setdefault(board, {})[sid] = i
            if fake:
                axis = ServoCalibration(2048, 1)
                bounds = (joint.lower, joint.upper)
            else:
                span = limits[name]
                if row["sign"] not in (-1, 1) or row["zero_counts"] is None or span is None:
                    raise ValueError(f"{name}: measured model zero, sign and travel are required")
                axis = ServoCalibration(row["zero_counts"], row["sign"])
                lo, hi = span
                if not 0 <= lo < hi <= 4095 or lo-axis.zero < -2048 or hi-axis.zero >= 2048:
                    raise ValueError(f"{name}: invalid travel or discontinuity inside travel")
                bounds = sorted((axis.to_radians(lo), axis.to_radians(hi)))
            self.axes.append(axis)
            lower.append(bounds[0])
            upper.append(bounds[1])
        self.lower, self.upper = np.array(lower), np.array(upper)


class RawFeetechBus(FeetechBus):
    def feedback(self):
        rows = {}
        for sid, (error, b) in self._sync_read(wire.FEEDBACK_ADDR, wire.FEEDBACK_LEN).items():
            count = wire.decode_signed(wire.u16(b[0], b[1]))
            rows[sid] = (count, b[wire.FB_VOLTAGE] * 0.1, b[wire.FB_TEMPERATURE],
                         error | b[wire.FB_STATUS])
        return rows


class FakeFeedbackBus(FakeServoBus):
    def feedback(self):
        frame = self.read_positions()
        return {sid: (round(q * 4096 / math.tau) + 2048, frame.voltage[sid],
                      frame.temperature[sid], frame.errors.get(sid, 0))
                for sid, q in frame.positions.items()}


class ServoBoards:
    def __init__(self, calibration, fake):
        self.cal = calibration
        self.boards = {}
        with ExitStack() as stack:
            for name, mapping in calibration.by_board.items():
                if fake:
                    bus = FakeFeedbackBus(name, mapping)
                else:
                    import serial

                    port = serial.Serial(calibration.ports[name], BAUD, timeout=0.005,
                                         write_timeout=0.02, exclusive=True)
                    stack.callback(port.close)
                    bus = RawFeetechBus(name, port, {sid: calibration.axes[i] for sid, i in mapping.items()})
                self.boards[name] = bus
            self.pool = stack.enter_context(ThreadPoolExecutor(max_workers=len(self.boards)))
            self.resources = stack.pop_all()

    def _all(self, operation):
        pending = [self.pool.submit(operation, name, bus) for name, bus in self.boards.items()]
        # Join every board even when the first board fails. A later torque-off
        # must never race a write from an earlier, partially completed operation.
        results, errors = [], []
        for job in pending:
            try:
                results.append(job.result())
            except Exception as exc:
                errors.append(exc)
        if errors:
            raise RuntimeError("; ".join(map(str, errors))) from errors[0]
        return results

    def read(self):
        return {sid: row for board in self._all(lambda _, bus: bus.feedback())
                for sid, row in board.items()}

    def _read_byte(self, address):
        def read_board(_, bus):
            replies = bus._sync_read(address, 1)
            values = {}
            for sid in bus.servo_ids:
                error, payload = replies.get(sid, (None, b""))
                values[sid] = payload[0] if error == 0 and len(payload) == 1 else None
            return values
        return {sid: value for board in self._all(read_board) for sid, value in board.items()}

    def position_modes(self):
        # HD-1910M register 33: 0 is current-limited position servo, 4 is position PD.
        modes = self._read_byte(33)
        invalid = {sid: mode for sid, mode in modes.items() if mode not in (0, 4)}
        if invalid:
            raise ValueError(f"position control unavailable: servo ID -> mode[33]: {invalid}")
        return modes

    def gains(self, *, saved=False):
        # HD-1910M seeds the working P byte (50) from EEPROM (21) at power-up.
        return self._read_byte(21 if saved else 50)

    def write(self, angles):
        self._all(lambda name, bus: bus.write_targets(
            {sid: angles[i] for sid, i in self.cal.by_board[name].items()}))

    def torque(self, enable):
        self._all(lambda _, bus: bus.set_torque(enable))

    def close(self):
        self.resources.close()
