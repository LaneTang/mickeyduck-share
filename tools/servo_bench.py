#!/usr/bin/env python3
"""Bench tool for Feetech HD-1910 servos on a Waveshare Bus Servo Adapter (A).

Needs only pyserial:  pip install pyserial
Registers are from the Feetech STS memory table (datasheets/FEETECH_STS_Register_Manual_official-text.md):
  5 ID, 40 torque enable, 55 EEPROM lock, 56 present position (2 bytes), 62 voltage (0.1 V), 63 temp (C).
Factory default: ID 1, 1 Mbps.

  python3 servo_bench.py PORT scan              # ping IDs 0..253
  python3 servo_bench.py PORT read 1            # position / voltage / temp, torque stays off
  python3 servo_bench.py PORT setid 1 10        # change ID 1 -> 10 (only ONE servo may have ID 1)
  python3 servo_bench.py PORT wiggle 10         # +-100 steps (~9 deg) around current pos, then torque off
  python3 servo_bench.py PORT watch 10 11 12    # live position readout, move joints by hand

PORT is e.g. /dev/ttyACM0 on the Pi, /dev/cu.usbmodem* on a Mac.
"""
import sys
import time

import serial

PING, READ, WRITE = 0x01, 0x02, 0x03
REG_ID, REG_TORQUE, REG_LOCK, REG_POS, REG_GOAL, REG_VOLT, REG_TEMP = 5, 40, 55, 56, 42, 62, 63


def checksum(body):
    return (~sum(body)) & 0xFF


def packet(sid, instr, params=b""):
    body = bytes([sid, len(params) + 2, instr]) + bytes(params)
    return b"\xff\xff" + body + bytes([checksum(body)])


class Bus:
    def __init__(self, port, baud=1_000_000):
        self.s = serial.Serial(port, baud, timeout=0.02)

    def tx(self, sid, instr, params=b""):
        self.s.reset_input_buffer()
        self.s.write(packet(sid, instr, params))
        self.s.flush()
        return self.rx()

    def rx(self):
        buf = self.s.read(6)
        while len(buf) >= 2 and buf[:2] != b"\xff\xff":
            buf = buf[1:]
        if len(buf) < 4:
            return None
        need = 4 + buf[3]
        buf += self.s.read(max(0, need - len(buf)))
        if len(buf) < need or checksum(buf[2:need - 1]) != buf[need - 1]:
            return None
        return {"id": buf[2], "err": buf[4], "data": buf[5:need - 1]}

    def ping(self, sid):
        return self.tx(sid, PING) is not None

    def read(self, sid, addr, n):
        r = self.tx(sid, READ, bytes([addr, n]))
        return None if r is None else r["data"]

    def write(self, sid, addr, data):
        return self.tx(sid, WRITE, bytes([addr]) + bytes(data))

    def pos(self, sid):
        d = self.read(sid, REG_POS, 2)
        if d is None or len(d) < 2:
            return None
        v = d[0] | (d[1] << 8)
        return -(v & 0x7FFF) if v & 0x8000 else v


def status(bus, sid):
    p = bus.pos(sid)
    v = bus.read(sid, REG_VOLT, 1)
    t = bus.read(sid, REG_TEMP, 1)
    if p is None:
        return f"ID {sid}: no reply"
    return f"ID {sid}: pos {p} ({p * 0.087:.1f} deg)  volt {v[0] / 10 if v else '?'} V  temp {t[0] if t else '?'} C"


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        sys.exit(1)
    bus, cmd, args = Bus(sys.argv[1]), sys.argv[2], [int(a) for a in sys.argv[3:]]

    if cmd == "scan":
        found = [i for i in range(254) if bus.ping(i)]
        print("found IDs:", found or "none")
    elif cmd == "read":
        for sid in args:
            print(status(bus, sid))
    elif cmd == "setid":
        old, new = args
        # Other servos may stay on the bus, as long as only ONE servo has ID `old`
        # (add servos one at a time: each new one arrives as factory ID 1).
        if not bus.ping(old):
            sys.exit(f"stop: no reply from ID {old}")
        if bus.ping(new):
            sys.exit(f"stop: ID {new} is already used on this bus")
        bus.write(old, REG_LOCK, [0])
        bus.write(old, REG_ID, [new])
        time.sleep(0.05)
        bus.write(new, REG_LOCK, [1])
        print("ok" if bus.ping(new) and not bus.ping(old) else "FAILED", f"{old} -> {new}")
    elif cmd == "wiggle":
        sid = args[0]
        p0 = bus.pos(sid)
        if p0 is None:
            sys.exit(f"ID {sid}: no reply")
        for target in (p0 + 100, p0 - 100, p0):
            bus.write(sid, REG_GOAL, [target & 0xFF, (target >> 8) & 0xFF])
            bus.write(sid, REG_TORQUE, [1])
            time.sleep(0.6)
            print(f"goal {target}  ->  {status(bus, sid)}")
        bus.write(sid, REG_TORQUE, [0])
        print("torque off")
    elif cmd == "watch":
        try:
            while True:
                print("  |  ".join(f"{s}:{bus.pos(s)}" for s in args), end="\r", flush=True)
                time.sleep(0.05)
        except KeyboardInterrupt:
            print()
    else:
        print(__doc__)


if __name__ == "__main__":
    main()
