"""Pi-host commissioning check for HD-1910M operating mode and saved/working P gains."""

import fcntl
import json
from pathlib import Path
import sys

import serial
from duck_core.adapters.feetech import protocol
from duck_core.adapters.feetech.bus import BAUD
from duck_core.joint_map import ids_by_bus


def read_byte(port, ids, address):
    request = protocol.sync_read(address, 1, ids)
    port.reset_input_buffer()
    port.write(request)
    port.flush()
    # Allow for the half-duplex adapter echoing the request before the replies.
    replies, bad = protocol.parse_replies(port.read(len(request) + 7 * len(ids)))
    if bad:
        print(f"{port.name}: register {address}: {bad} bad checksum(s)", file=sys.stderr)
    result = {}
    for reply in replies:
        if reply.servo_id in ids:
            valid = reply.servo_id not in result and not reply.error and len(reply.params) == 1
            result[reply.servo_id] = reply.params[0] if valid else None
    return result


def read_boards(dashboard):
    with (dashboard / ".run.lock").open("rb") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit("Board owner active. No serial ports opened.") from None
        ports = json.loads((dashboard / "calibration.json").read_text())["ports"]
        if sorted(ports.values()) != ["L", "R", "U"]:
            raise ValueError("expected one configured port each for L, R and U")
        by_bus = ids_by_bus()
        rows = []
        for path, board in sorted(ports.items()):
            ids = by_bus[{"L": "left", "R": "right", "U": "neck"}[board]]
            try:
                with serial.Serial(path, BAUD, timeout=0.04, write_timeout=0.04, exclusive=True) as port:
                    mode = read_byte(port, ids, 33)
                    saved = read_byte(port, ids, 21)
                    working = read_byte(port, ids, 50)
            except (OSError, serial.SerialException) as exc:
                print(f"{board} ({path}): {exc}", file=sys.stderr)
                mode, saved, working = {}, {}, {}
            for sid in ids:
                rows.append(dict(board=board, id=sid, mode=mode.get(sid),
                                 saved_p=saved.get(sid), working_p=working.get(sid)))
        return rows


if __name__ == "__main__":
    rows = read_boards(Path.home() / "servo_dash")
    print(json.dumps(rows, indent=2))
    sys.exit(int(any(None in row.values() for row in rows)))
