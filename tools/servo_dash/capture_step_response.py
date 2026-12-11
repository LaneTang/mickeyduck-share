"""Capture small supported servo steps with the dashboard stopped.

Run with the Pi serial environment. The selected servos must already have torque
enabled. Output includes timestamps and verified gain for actuator fitting.
"""
import argparse
import csv
import fcntl
import json
import time
from contextlib import ExitStack
from pathlib import Path

import serial


def exchange(port, sid, instruction, params):
    body = [sid, len(params) + 2, instruction, *params]
    request = bytes([255, 255, *body, ~sum(body) & 255])
    port.reset_input_buffer()
    port.write(request)
    port.flush()
    deadline = time.monotonic() + 0.06
    data = bytearray()
    while time.monotonic() < deadline:
        data.extend(port.read(port.in_waiting or 1))
        if data.startswith(request):
            del data[:len(request)]
        if len(data) >= 4 and len(data) >= data[3] + 4:
            packet = data[:data[3] + 4]
            if packet[:3] != bytes([255, 255, sid]) or sum(packet[2:]) % 256 != 255 or packet[4]:
                raise RuntimeError(f"Invalid reply from servo {sid}: {packet.hex()}")
            return packet[5:-1]
    raise RuntimeError(f"Servo {sid} response timeout")


def read(port, sid, address, length=1):
    payload = exchange(port, sid, 2, [address, length])
    if len(payload) != length:
        raise RuntimeError(f"Servo {sid} register {address} reply length mismatch")
    return int.from_bytes(payload, "little")


def write(port, sid, address, value, length=1):
    exchange(port, sid, 3, [address, *value.to_bytes(length, "little")])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--support", choices=["feet_loaded", "feet_clear"], required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    dashboard = Path.home() / "servo_dash"
    calibration = json.loads((dashboard / "calibration.json").read_text())
    with ExitStack() as stack:
        lock = stack.enter_context((dashboard / ".run.lock").open("rb"))
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        ports = {board: stack.enter_context(serial.Serial(path, 1000000, timeout=.001,
                                                         write_timeout=.05, exclusive=True))
                 for path, board in calibration["ports"].items()}
        output = stack.enter_context(args.output.open("x"))
        writer = csv.writer(output)
        writer.writerow(["support", "id", "joint", "gain", "phase", "elapsed_s",
                         "goal_raw", "position_raw", "load_raw", "voltage", "current_raw"])
        for sid in (21, 23, 33):
            joint = calibration["joints"][str(sid)]
            port = ports[joint["board"]]
            if read(port, sid, 40) != 1:
                raise RuntimeError(f"Servo {sid} torque is off")
            initial_p = read(port, sid, 50)
            center = read(port, sid, 56, 2)
            if not joint["range_min"] <= center - 23 < center + 23 <= joint["range_max"]:
                raise RuntimeError(f"Servo {sid} step outside calibrated travel")
            try:
                write(port, sid, 42, center, 2)
                for gain in (5, 32):
                    write(port, sid, 50, gain)
                    for phase, offset in (("baseline", 0), ("positive", 23),
                                          ("return", 0), ("negative", -23), ("return", 0)):
                        goal = center + offset
                        write(port, sid, 42, goal, 2)
                        start = time.monotonic()
                        deadline = start
                        while time.monotonic() - start < 0.6:
                            if read(port, sid, 50) != gain or read(port, sid, 40) != 1:
                                raise RuntimeError(f"Servo {sid} gain or torque changed")
                            position = read(port, sid, 56, 2)
                            load = read(port, sid, 60, 2)
                            voltage = read(port, sid, 62) / 10
                            current = read(port, sid, 69, 2)
                            writer.writerow([args.support, sid, joint["joint"], gain, phase,
                                             time.monotonic()-start, goal, position, load, voltage, current])
                            output.flush()
                            if voltage < 6 or abs(position-center) > 115:
                                raise RuntimeError(f"Servo {sid} voltage or displacement exceeded trial bounds")
                            deadline += .02
                            time.sleep(max(0, deadline-time.monotonic()))
            finally:
                # Return to the measured starting pose and restore this servo's gain.
                try:
                    write(port, sid, 42, center, 2)
                finally:
                    write(port, sid, 50, initial_p)
            print(f"Captured {sid} at P5 and P32", flush=True)


if __name__ == "__main__":
    main()
