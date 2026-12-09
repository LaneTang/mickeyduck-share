#!/usr/bin/env python3
"""MickeyDuck servo dashboard: scan buses, set IDs, wiggle, zero, record calibration.

Runs on the Pi (needs the serial ports). Only dependency: pyserial.
    python3 server.py --host 100.71.225.97 --port 8080
Bind to the Tailscale IP so nobody else on campus Wi-Fi can move the servos.

Registers (Feetech STS memory table, datasheets/FEETECH_STS_Register_Manual_official-text.md):
 5 ID | 9/11 min/max angle limit | 31 position offset | 40 torque (0 off, 1 on, 128 = current pos -> 2048)
 42 goal position | 55 EEPROM lock | 56 pos | 58 speed | 60 load | 62 volt (0.1 V) | 63 temp | 65 status | 69 current (6.5 mA)
"""

import argparse
import glob
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import serial

HERE = Path(__file__).resolve().parent
CALIB = HERE / "calibration.json"
PING, READ, WRITE = 0x01, 0x02, 0x03
SEAM_MARGIN = 200  # steps (~17 deg) kept away from the 0/4095 encoder seam when moving

# Joint map, same as ~/mickeyduck/duck_core/joint_map.py on the Pi.
BOARDS = {
    "L": [(20, "left_hip_yaw"), (21, "left_hip_roll"), (22, "left_hip_pitch"), (23, "left_knee"), (24, "left_ankle")],
    "R": [(10, "right_hip_yaw"), (11, "right_hip_roll"), (12, "right_hip_pitch"), (13, "right_knee"), (14, "right_ankle")],
    "U": [(30, "neck_pitch"), (31, "head_pitch"), (32, "head_yaw"), (33, "head_roll"), (29, "mouth")],
}


def checksum(body):
    return (~sum(body)) & 0xFF


def packet(sid, instr, params=b""):
    body = bytes([sid, len(params) + 2, instr]) + bytes(params)
    return b"\xff\xff" + body + bytes([checksum(body)])


def s16(lo, hi):  # sign-magnitude, bit 15 = sign
    v = lo | (hi << 8)
    return -(v & 0x7FFF) if v & 0x8000 else v


class Bus:
    def __init__(self, port):
        self.port = port
        self.s = serial.Serial(port, 1_000_000, timeout=0.01)
        self.lock = threading.Lock()

    def tx(self, sid, instr, params=b"", tries=3):
        for _ in range(tries):
            try:
                self.s.reset_input_buffer()
                self.s.write(packet(sid, instr, params))
                self.s.flush()
                r = self._rx(sid)
            except Exception:  # SerialException, OSError, termios.error after a USB reset
                # USB board unplugged/replugged: reopen once and retry
                try:
                    self.s.close()
                    time.sleep(0.2)
                    self.s = serial.Serial(self.port, 1_000_000, timeout=0.01)
                except Exception:
                    pass
                r = None
            if r is not None:
                return r
        return None

    def _rx(self, sid):
        buf = self.s.read(6)
        while len(buf) >= 2 and buf[:2] != b"\xff\xff":
            buf = buf[1:]
        if len(buf) < 4:
            return None
        need = 4 + buf[3]
        if len(buf) < need:
            buf += self.s.read(need - len(buf))
        if len(buf) < need or buf[2] != sid or checksum(buf[2 : need - 1]) != buf[need - 1]:
            return None
        return {"err": buf[4], "data": buf[5 : need - 1]}

    def ping(self, sid, tries=1):
        return self.tx(sid, PING, tries=tries) is not None

    def read(self, sid, addr, n):
        r = self.tx(sid, READ, bytes([addr, n]))
        return None if r is None or len(r["data"]) != n else r["data"]

    def write(self, sid, addr, data):
        return self.tx(sid, WRITE, bytes([addr]) + bytes(data)) is not None

    def pos(self, sid):
        d = self.read(sid, 56, 2)
        return None if d is None else s16(d[0], d[1])

    def quality(self, sid, n=20):
        return sum(self.ping(sid) for _ in range(n)) / n


BUSES: dict[str, Bus] = {}
BUSES_LOCK = threading.Lock()


def bus_for(port):
    if port not in list_ports():
        raise ValueError(f"unknown port {port}")
    with BUSES_LOCK:
        if port not in BUSES:
            BUSES[port] = Bus(port)
        return BUSES[port]


def list_ports():
    ports = sorted(glob.glob("/dev/serial/by-id/*")) + [p for p in ("/dev/ttyAMA0", "/dev/ttyAMA2", "/dev/ttyAMA3") if os.path.exists(p)]
    return ports


def checks():
    return {
        "ports": list_ports(),
        "i2c-1": os.path.exists("/dev/i2c-1"),
        "usb_cameras": sorted(glob.glob("/dev/v4l/by-id/*")),
    }


def load_calib():
    if CALIB.exists():
        return json.loads(CALIB.read_text())
    return {"ports": {}, "joints": {}}


def save_calib(c):
    tmp = CALIB.with_suffix(".tmp")
    tmp.write_text(json.dumps(c, indent=2, sort_keys=True))
    tmp.replace(CALIB)


CAL_LOCK = threading.Lock()


def joint_name(sid):
    for joints in BOARDS.values():
        for jid, name in joints:
            if jid == sid:
                return name
    return None


# ---------- actions ----------


def do_scan(bus):
    found = []
    for i in range(254):
        if bus.ping(i, tries=1):
            found.append(i)
    out = []
    for i in found:
        q = bus.quality(i)
        lim = bus.read(i, 9, 4)
        ofs = bus.read(i, 31, 2)
        out.append(
            {
                "id": i,
                "joint": joint_name(i),
                "quality": q,
                "min_limit": None if lim is None else lim[0] | lim[1] << 8,
                "max_limit": None if lim is None else lim[2] | lim[3] << 8,
                "offset_raw": None if ofs is None else ofs[0] | ofs[1] << 8,
            }
        )
    return {"servos": out}


def do_state(bus, ids):
    out = {}
    for i in ids:
        d = bus.read(i, 56, 10)
        t = bus.read(i, 40, 1)
        c = bus.read(i, 69, 2)
        if d is None:
            out[i] = None
            continue
        load = d[4] | d[5] << 8
        out[i] = {
            "pos": s16(d[0], d[1]),
            "speed": s16(d[2], d[3]),
            "load": -(load & 0x3FF) if load & 0x400 else load & 0x3FF,
            "volt": d[6] / 10,
            "temp": d[7],
            "status": d[9],
            "torque": None if t is None else t[0],
            "current_ma": None if c is None else round(s16(c[0], c[1]) * 6.5),
        }
    return out


def do_setid(bus, old, new):
    if not 0 <= new <= 253:
        raise ValueError("ID must be 0-253")
    if bus.quality(old) < 0.9:
        raise ValueError(f"ID {old} replies badly: more than one servo may have ID {old}. Unplug the others first.")
    if bus.ping(new, tries=2):
        raise ValueError(f"ID {new} is already on this bus")
    bus.write(old, 55, [0])
    bus.write(old, 5, [new])
    time.sleep(0.05)
    bus.write(new, 55, [1])
    if not bus.ping(new, tries=3):
        raise RuntimeError("no reply on the new ID; scan again")
    return {"msg": f"ID {old} -> {new}"}


def do_torque(bus, sid, on):
    if on:
        p = bus.pos(sid)
        if p is None:
            raise RuntimeError("no reply")
        bus.write(sid, 42, [p & 0xFF, (p >> 8) & 0xFF])  # hold where it is
    if not bus.write(sid, 40, [1 if on else 0]):
        raise RuntimeError("no reply")
    return {"msg": f"ID {sid} torque {'on' if on else 'off'}"}


def do_wiggle(bus, sid, amp):
    amp = max(20, min(int(amp), 300))
    p0 = bus.pos(sid)
    if p0 is None:
        raise RuntimeError("no reply")
    if not (SEAM_MARGIN + amp <= p0 <= 4095 - SEAM_MARGIN - amp):
        raise ValueError(f"position {p0} is too close to the 0/4095 seam. Pose the joint at neutral and press 'Set zero here' first.")
    seen = []
    try:
        bus.write(sid, 42, [p0 & 0xFF, p0 >> 8])
        bus.write(sid, 40, [1])
        for target in (p0 + amp, p0 - amp, p0):
            bus.write(sid, 42, [target & 0xFF, target >> 8])
            time.sleep(0.5)
            seen.append(bus.pos(sid))
    finally:
        bus.write(sid, 40, [0])
    return {"msg": f"ID {sid} wiggle: start {p0}, + then - {amp} steps, reached {seen}, torque off"}


def ofs_dec(r):  # HD-1910 reg 31: bit 15 = sign (tested 2026-12-09; the STS manual's bit-11 rule is wrong here)
    return -(r & 0x7FFF) if r & 0x8000 else r


def ofs_enc(v):
    v = max(-2047, min(2047, v))
    return v if v >= 0 else 0x8000 | -v


def _write_ofs(bus, sid, v):
    raw = ofs_enc(v)
    bus.write(sid, 55, [0])
    bus.write(sid, 31, [raw & 0xFF, raw >> 8])
    time.sleep(0.05)
    bus.write(sid, 55, [1])
    time.sleep(0.05)
    return bus.pos(sid)


def do_zero(bus, sid):
    """Make the current position read 2048 by writing the offset register 31 (EEPROM).

    The HD-1910 ignores the STS 'write 128 to reg 40' shortcut (tested 2026-12-09), and
    the offset's sign convention is not in the manual, so try one sign, check, else the other.
    """
    bus.write(sid, 40, [0])
    d = bus.read(sid, 31, 2)
    p = bus.pos(sid)
    if d is None or p is None:
        raise RuntimeError("no reply")
    old = ofs_dec(d[0] | d[1] << 8)
    # reading = raw - offset (tested). The position does not wrap at 4096 and can go negative
    # after crossing the seam; a power cycle resets that.
    err = p - 2048
    if abs(old + err) > 2047:
        err = (p % 4096) - 2048
    cand = max(-2047, min(2047, old + err))
    q = _write_ofs(bus, sid, cand)
    if q is not None and abs(q - 2048) <= 15:
        return {"msg": f"ID {sid} zeroed: offset {old} -> {cand}, now reads {q}", "pos": q, "offset": cand}
    tried = [(cand, q)]
    q = _write_ofs(bus, sid, old)
    raise RuntimeError(f"zero failed, offset restored to {old} (reads {q}); tried {tried}. If it reads beyond 0..4095, power-cycle the servos and try again.")


def do_presence(bus, ids):
    """Quick live scan: which of these IDs answer, and how cleanly (5 pings each)."""
    out = []
    for i in ids:
        if bus.ping(i, tries=2):
            q = sum(bus.ping(i) for _ in range(5)) / 5
            out.append({"id": i, "joint": joint_name(i), "quality": q})
    return {"servos": out}


def do_record(board, sid, field, value):
    with CAL_LOCK:
        c = load_calib()
        j = c["joints"].setdefault(str(sid), {"board": board, "joint": joint_name(sid)})
        j[field] = value
        j["updated"] = time.strftime("%Y-%m-%d %H:%M:%S")
        save_calib(c)
        return {"msg": f"ID {sid} {field} = {value}", "calib": c}


def do_label(port, board):
    with CAL_LOCK:
        c = load_calib()
        c["ports"][port] = board
        save_calib(c)
        return {"calib": c}


# ---------- HTTP ----------


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send(self, code, obj, ctype="application/json"):
        body = obj if isinstance(obj, bytes) else json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        try:
            if self.path in ("/", "/index.html"):
                return self.send(200, (HERE / "index.html").read_bytes(), "text/html; charset=utf-8")
            if self.path == "/api/info":
                return self.send(200, {"checks": checks(), "boards": BOARDS, "calib": load_calib()})
            return self.send(404, {"error": "not found"})
        except Exception as e:  # noqa: BLE001
            self.send(500, {"error": str(e)})

    def do_POST(self):
        try:
            req = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
            path = self.path
            if path == "/api/label":
                return self.send(200, do_label(req["port"], req["board"]))
            if path == "/api/record":
                return self.send(200, do_record(req["board"], int(req["id"]), req["field"], req["value"]))
            bus = bus_for(req["port"])
            with bus.lock:
                if path == "/api/scan":
                    res = do_scan(bus)
                elif path == "/api/presence":
                    res = do_presence(bus, [int(i) for i in req["ids"]])
                elif path == "/api/state":
                    res = do_state(bus, [int(i) for i in req["ids"]])
                elif path == "/api/setid":
                    res = do_setid(bus, int(req["id"]), int(req["new"]))
                elif path == "/api/torque":
                    res = do_torque(bus, int(req["id"]), bool(req["on"]))
                elif path == "/api/wiggle":
                    res = do_wiggle(bus, int(req["id"]), req.get("amp", 100))
                elif path == "/api/zero":
                    res = do_zero(bus, int(req["id"]))
                else:
                    return self.send(404, {"error": "not found"})
            self.send(200, res)
        except (ValueError, RuntimeError, KeyError) as e:
            self.send(400, {"error": str(e)})
        except Exception as e:  # noqa: BLE001
            self.send(500, {"error": f"{type(e).__name__}: {e}"})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8080)
    a = ap.parse_args()
    print(f"servo dashboard on http://{a.host}:{a.port}", flush=True)
    ThreadingHTTPServer((a.host, a.port), H).serve_forever()


if __name__ == "__main__":
    main()
