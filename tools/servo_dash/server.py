#!/usr/bin/env python3
"""MickeyDuck bench dashboard: servos (scan, IDs, wiggle, hold, calibration) and sensors (ToF, camera, BNO08x IMU).

Runs on the Pi. Needs pyserial; sensors also need adafruit-circuitpython-vl53l0x, adafruit-blinka,
gpiod 2.x, opencv-python-headless, numpy (all in ~/tof_venv). Missing sensor libs only disable that sensor.
    ~/tof_venv/bin/python server.py --host 100.71.225.97 --port 8080
Bind to the Tailscale IP so nobody else on campus Wi-Fi can move the servos.

Registers (Feetech STS memory table, datasheets/FEETECH_STS_Register_Manual_official-text.md):
 5 ID | 9/11 min/max angle limit | 31 position offset | 40 torque (0 off, 1 on, 128 = current pos -> 2048)
 42 goal position | 55 EEPROM lock | 56 pos | 58 speed | 60 load | 62 volt (0.1 V) | 63 temp | 65 status | 69 current (6.5 mA)
"""

import argparse
import collections
import fcntl
import glob
import math
import json
import os
import shutil
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import serial

import policy_test

HERE = Path(__file__).resolve().parent
CALIB = HERE / "calibration.json"
CAPTURES = HERE / "captures"
PING, READ, WRITE = 0x01, 0x02, 0x03
SEAM_MARGIN = 200  # steps (~17 deg) kept away from the 0/4095 encoder seam when moving

# Joint map, same as ~/mickeyduck/duck_core/joint_map.py on the Pi.
BOARDS = {
    "L": [(20, "left_hip_yaw"), (21, "left_hip_roll"), (22, "left_hip_pitch"), (23, "left_knee"), (24, "left_ankle")],
    "R": [(10, "right_hip_yaw"), (11, "right_hip_roll"), (12, "right_hip_pitch"), (13, "right_knee"), (14, "right_ankle")],
    "U": [(30, "neck_pitch"), (31, "head_pitch"), (32, "head_yaw"), (33, "head_roll"), (34, "mouth")],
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


WIDENED = []  # log of limits widened so a hold does not jump


def _fit_limits(bus, sid, p, margin=5):
    """The servo clamps goals to its angle limits: a hold outside them would jump. Widen to include p."""
    lim = bus.read(sid, 9, 4)
    if lim is None:
        return None
    lo, hi = lim[0] | lim[1] << 8, lim[2] | lim[3] << 8
    if lo <= p <= hi or not 0 <= p <= 4095:
        return None
    nlo, nhi = min(lo, max(0, p - margin)), max(hi, min(4095, p + margin))
    _write_limits(bus, sid, nlo, nhi)
    WIDENED.append({"id": sid, "pos": p, "old": [lo, hi], "new": [nlo, nhi], "time": time.strftime("%H:%M:%S")})
    with CAL_LOCK:
        c = load_calib()
        j = c["joints"].setdefault(str(sid), {})
        j.update({"range_min": nlo, "range_max": nhi, "widened": time.strftime("%Y-%m-%d %H:%M:%S")})
        save_calib(c)
    return (lo, hi, nlo, nhi)


def do_torque(bus, sid, on):
    note = ""
    if on:
        p = bus.pos(sid)
        if p is None:
            raise RuntimeError("no reply")
        if not 0 <= p <= 4095:
            raise RuntimeError(f"position {p} is outside 0..4095 (encoder seam): not holding. Power-cycle, then re-home this joint.")
        w = _fit_limits(bus, sid, p)
        if w:
            note = f" (limits widened {w[0]}..{w[1]} -> {w[2]}..{w[3]} so it does not jump)"
        bus.write(sid, 42, [p & 0xFF, (p >> 8) & 0xFF])  # hold where it is
    if not bus.write(sid, 40, [1 if on else 0]):
        raise RuntimeError("no reply")
    return {"msg": f"ID {sid} torque {'on' if on else 'off'}{note}"}


def do_wiggle(bus, sid, amp):
    amp = max(20, min(int(amp), 300))
    p0 = bus.pos(sid)
    if p0 is None:
        raise RuntimeError("no reply")
    if not (SEAM_MARGIN + amp <= p0 <= 4095 - SEAM_MARGIN - amp):
        raise ValueError(f"position {p0} is too close to the 0/4095 seam. Pose the joint at neutral and press 'Set zero here' first.")
    lim = bus.read(sid, 9, 4)
    if lim is not None:
        lo, hi = lim[0] | lim[1] << 8, lim[2] | lim[3] << 8
        if (lo, hi) != (0, 4095):
            amp = min(amp, p0 - lo - 10, hi - p0 - 10)
            if amp < 20:
                raise ValueError(f"position {p0} is at the edge of its calibrated range {lo}..{hi}. Move it toward the middle first.")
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


# ---------- servo limits, overall status ----------


def _write_limits(bus, sid, lo, hi):
    """Angle limits 9/11 (EEPROM). Never write 0/0 (that switches some STS servos to wheel mode)."""
    lo, hi = max(0, min(4095, int(lo))), max(0, min(4095, int(hi)))
    if hi <= lo:
        raise ValueError(f"ID {sid}: bad limits {lo}..{hi}")
    bus.write(sid, 55, [0])
    bus.write(sid, 9, [lo & 0xFF, lo >> 8, hi & 0xFF, hi >> 8])
    time.sleep(0.05)
    bus.write(sid, 55, [1])
    d = bus.read(sid, 9, 4)
    got = None if d is None else (d[0] | d[1] << 8, d[2] | d[3] << 8)
    if got != (lo, hi):
        raise RuntimeError(f"ID {sid}: limits read back {got}, wanted {(lo, hi)}")
    return got


def servo_status(bus, sid):
    d = bus.read(sid, 56, 10)
    if d is None:
        return None
    t = bus.read(sid, 40, 1)
    return {
        "pos": s16(d[0], d[1]),
        "volt": d[6] / 10,
        "temp": d[7],
        "status": d[9],
        "torque": None if t is None else t[0],
    }


STATUS_BITS = {0: "voltage", 1: "sensor", 2: "overheat", 3: "overcurrent", 5: "overload"}


def board_ports():
    """{port: board} for labelled ports that are plugged in, plus unlabelled USB boards as '?'."""
    labels = load_calib()["ports"]
    out = {}
    for p in list_ports():
        if p in labels:
            out[p] = labels[p]
        elif p.startswith("/dev/serial/by-id/"):
            out[p] = "?"
    return out


def do_status():
    if POLICY.mode != "idle":
        return {"boards": [], "policy_running": POLICY.mode, "sensors": sensors_summary(), "time": time.strftime("%H:%M:%S")}
    boards = []
    for port, b in board_ports().items():
        expected = [i for i, _ in BOARDS.get(b, [])]
        entry = {"port": port, "board": b, "servos": []}
        if not expected:
            boards.append(entry)
            continue
        bus = bus_for(port)
        with bus.lock:
            if CAL.get("port") == port and CAL.get("running"):
                cached = CAL.get("joints", {})
                for i in expected:
                    j = cached.get(i)
                    entry["servos"].append({"id": i, "joint": joint_name(i), "ok": j is not None, **({"pos": j["pos"]} if j else {})})
                entry["calibrating"] = True
            else:
                for i in expected:
                    st = servo_status(bus, i) if bus.ping(i, tries=1) else None
                    row = {"id": i, "joint": joint_name(i), "ok": st is not None}
                    if st:
                        row.update(st)
                        row["errors"] = [n for bit, n in STATUS_BITS.items() if st["status"] >> bit & 1]
                    entry["servos"].append(row)
        boards.append(entry)
    return {"boards": boards, "sensors": sensors_summary(), "time": time.strftime("%H:%M:%S")}


# ---------- LeRobot-style calibration (so101: set half-turn homing, then record range of motion) ----------
# 1. torque off, pose every joint of the board at its middle / zero pose -> offset so it reads 2048
#    (limits reset to 0..4095 first, like lerobot reset_calibration)
# 2. record: stream positions while the user moves each joint by hand to both mechanical ends
# 3. stop: min/max -> limits 9/11 in the servo + calibration.json

CAL = {"running": False}
CAL_THREAD_LOCK = threading.Lock()


def cal_home(port, board):
    bus = bus_for(port)
    res = {}
    with bus.lock:
        for sid, _ in BOARDS[board]:
            if not bus.ping(sid, tries=2):
                res[sid] = {"error": "not on bus"}
                continue
            try:
                bus.write(sid, 40, [0])
                _write_limits(bus, sid, 0, 4095)
                res[sid] = do_zero(bus, sid)
            except (RuntimeError, ValueError) as e:
                res[sid] = {"error": str(e)}
    with CAL_LOCK:
        c = load_calib()
        for sid, r in res.items():
            if "offset" in r:
                j = c["joints"].setdefault(str(sid), {})
                j.update({"board": board, "joint": joint_name(sid), "offset": r["offset"], "homed": time.strftime("%Y-%m-%d %H:%M:%S")})
                for k in ("range_min", "range_max", "ranged"):
                    j.pop(k, None)
        save_calib(c)
    return {"results": res}


def _cal_loop(bus, ids):
    while CAL["running"]:
        with bus.lock:
            for sid in ids:
                p = bus.pos(sid)
                if p is None:
                    continue
                j = CAL["joints"].get(sid)
                if j is None:
                    CAL["joints"][sid] = {"pos": p, "min": p, "max": p}
                else:
                    j["pos"] = p
                    j["min"] = min(j["min"], p)
                    j["max"] = max(j["max"], p)
        time.sleep(0.02)


def cal_start(port, board):
    with CAL_THREAD_LOCK:
        if CAL.get("running"):
            raise ValueError(f"already recording board {CAL['board']}")
        bus = bus_for(port)
        with bus.lock:
            ids = [sid for sid, _ in BOARDS[board] if bus.ping(sid, tries=2)]
            for sid in ids:
                bus.write(sid, 40, [0])  # torque off so the joints move by hand
        if not ids:
            raise ValueError(f"no {board} servos on this bus")
        CAL.clear()
        CAL.update({"running": True, "port": port, "board": board, "ids": ids, "joints": {}, "started": time.time()})
        threading.Thread(target=_cal_loop, args=(bus, ids), daemon=True).start()
    return {"msg": f"recording {board}: {ids}. Move each joint to both mechanical ends, then Stop & save."}


def cal_stop(save, write_limits, min_span=50):
    with CAL_THREAD_LOCK:
        if not CAL.get("running"):
            raise ValueError("not recording")
        CAL["running"] = False
        time.sleep(0.1)
        if not save:
            return {"msg": "recording cancelled, nothing saved"}
        bus, board, joints = bus_for(CAL["port"]), CAL["board"], dict(CAL["joints"])
    res = {}
    with bus.lock:
        for sid, j in joints.items():
            span = j["max"] - j["min"]
            if span < min_span:
                res[sid] = {"error": f"only moved {span} steps: skipped"}
                continue
            r = {"min": j["min"], "max": j["max"], "span_deg": round(span * 360 / 4096, 1)}
            if j["min"] < 0 or j["max"] > 4095:
                r["warning"] = "range crosses the encoder seam: limits clamped to 0..4095, re-home this joint"
            if write_limits:
                try:
                    r["limits"] = _write_limits(bus, sid, j["min"], j["max"])
                except (RuntimeError, ValueError) as e:
                    r["error"] = str(e)
            res[sid] = r
    with CAL_LOCK:
        c = load_calib()
        for sid, r in res.items():
            if "min" in r:
                jj = c["joints"].setdefault(str(sid), {})
                jj.update({"board": board, "joint": joint_name(sid), "range_min": r["min"], "range_max": r["max"],
                           "limits_written": "limits" in r, "ranged": time.strftime("%Y-%m-%d %H:%M:%S")})
        save_calib(c)
    return {"results": res}


def cal_reset_limits(port, board):
    bus = bus_for(port)
    res = {}
    with bus.lock:
        for sid, _ in BOARDS[board]:
            if bus.ping(sid, tries=2):
                try:
                    res[sid] = _write_limits(bus, sid, 0, 4095)
                except (RuntimeError, ValueError) as e:
                    res[sid] = str(e)
    return {"results": res}


def cal_status():
    out = {k: CAL.get(k) for k in ("running", "board", "port", "ids")}
    running = bool(CAL.get("running"))
    out["joints"] = {str(k): v for k, v in CAL.get("joints", {}).items()} if running else {}
    out["elapsed"] = round(time.time() - CAL["started"], 1) if running else None
    return out


# ---------- whole-robot hold and named poses (HOME position = start of every experiment) ----------


def _all_buses():
    """[(board, bus, [present ids])] for every plugged-in labelled board."""
    out = []
    for port, b in board_ports().items():
        if b not in BOARDS:
            continue
        bus = bus_for(port)
        with bus.lock:
            ids = [sid for sid, _ in BOARDS[b] if bus.ping(sid, tries=2)]
        out.append((b, bus, ids))
    return out


def do_hold_all(on):
    if CAL.get("running"):
        raise ValueError("range recording is running: stop it first")
    done, failed, notes = [], [], []
    for _, bus, ids in _all_buses():
        with bus.lock:
            for sid in ids:
                try:
                    r = do_torque(bus, sid, on)
                    done.append(sid)
                    if "widened" in r["msg"]:
                        notes.append(r["msg"])
                except (RuntimeError, ValueError) as e:
                    failed.append(f"{sid}: {e}")
    msg = f"torque {'on (holding)' if on else 'off'}: {len(done)} servos"
    if failed:
        msg += f"; NOT holding {failed}"
    if notes:
        msg += "; " + "; ".join(notes)
    return {"msg": msg, "ids": done, "failed": failed, "widened": notes}


def do_pose_save(name):
    pose, missing = {}, []
    for b, bus, ids in _all_buses():
        with bus.lock:
            for sid, _ in BOARDS[b]:
                p = bus.pos(sid) if sid in ids else None
                if p is None:
                    missing.append(sid)
                else:
                    pose[str(sid)] = p
    if not pose:
        raise ValueError("no servos answer")
    with CAL_LOCK:
        c = load_calib()
        c.setdefault("poses", {})[name] = {"positions": pose, "saved": time.strftime("%Y-%m-%d %H:%M:%S"), "missing": missing}
        save_calib(c)
    return {"msg": f"saved pose '{name}': {len(pose)} servos" + (f", missing {missing}" if missing else ""), "positions": pose, "missing": missing}


def do_home_save():
    """Save the current pose as HOME: the pose 'Go to HOME' moves to and the policy's HOME (policy_map home_raw)."""
    if CAL.get("running"):
        raise ValueError("range recording is running: stop it first")
    if POLICY.mode != "idle":
        raise ValueError("stop the policy first")
    shutil.copy(CALIB, CALIB.with_name(f"calibration.json.bak_home_{time.strftime('%Y%m%d_%H%M%S')}"))
    r = do_pose_save("policy_home")
    pos = r["positions"]
    with CAL_LOCK:
        c = load_calib()
        pm = c.setdefault("policy_map", {})
        done = []
        for name, e in pm.items():
            sid = policy_id_of(name)
            if sid is not None and str(sid) in pos:
                e.update({"id": sid, "home_raw": pos[str(sid)], "home_captured": time.strftime("%Y-%m-%d %H:%M:%S")})
                done.append(name)
        save_calib(c)
    r["msg"] = f"HOME saved: {len(pos)} servos, policy HOME updated for {len(done)} joints" + (f", missing {r['missing']}" if r["missing"] else "")
    return r


def do_pose_go(name, seconds):
    if CAL.get("running"):
        raise ValueError("range recording is running: stop it first")
    target = load_calib().get("poses", {}).get(name, {}).get("positions")
    if not target:
        raise ValueError(f"no saved pose '{name}'")
    seconds = max(1.0, min(10.0, float(seconds)))
    plan = []  # (bus, sid, start, goal)
    for _, bus, ids in _all_buses():
        with bus.lock:
            for sid in ids:
                if str(sid) not in target:
                    continue
                p = bus.pos(sid)
                if p is None:
                    continue
                g = int(target[str(sid)])
                if not (0 <= p <= 4095 and 0 <= g <= 4095):
                    continue
                _fit_limits(bus, sid, p)
                _fit_limits(bus, sid, g)
                bus.write(sid, 42, [p & 0xFF, (p >> 8) & 0xFF])  # hold where it is first: no jump
                bus.write(sid, 40, [1])
                plan.append((bus, sid, p, g))
    if not plan:
        raise ValueError("none of the saved servos answer")
    steps = int(seconds * 25)
    for k in range(1, steps + 1):
        a = k / steps
        a = a * a * (3 - 2 * a)  # smooth start and stop
        for bus, sid, p0, g in plan:
            v = round(p0 + (g - p0) * a)
            with bus.lock:
                bus.write(sid, 42, [v & 0xFF, (v >> 8) & 0xFF])
        time.sleep(seconds / steps)
    time.sleep(0.3)
    err = {}
    for bus, sid, _, g in plan:
        with bus.lock:
            p = bus.pos(sid)
        err[sid] = None if p is None else p - g
    worst = max((abs(e) for e in err.values() if e is not None), default=0)
    return {"msg": f"moved {len(plan)} servos to '{name}' in {seconds:g} s, holding; worst error {worst} steps ({worst * 360 / 4096:.1f} deg)", "error_steps": err}


# ---------- sensors ----------


def stats(vals):
    if not vals:
        return None
    m = sum(vals) / len(vals)
    sd = math.sqrt(sum((v - m) ** 2 for v in vals) / len(vals))
    return {"mean": round(m, 1), "std": round(sd, 1), "min": min(vals), "max": max(vals), "n": len(vals)}


class ToF:
    """VL53L0X on /dev/i2c-1 at 0x29. Re-inits on its own after unplug/replug."""

    NO_TARGET = 8190

    def __init__(self):
        self.lock = threading.Lock()
        self.samples = collections.deque(maxlen=600)  # (t, mm or None)
        self.state = "starting"
        self.error = None
        self.capture = None

    def run(self):
        try:
            import adafruit_vl53l0x
            import board
            import busio
        except Exception as e:  # noqa: BLE001
            self.state, self.error = "no driver", f"{type(e).__name__}: {e}"
            return
        dev = None
        while True:
            try:
                if dev is None:
                    dev = adafruit_vl53l0x.VL53L0X(busio.I2C(board.SCL, board.SDA))
                    self.state, self.error = "ok", None
                mm = dev.range
                t = time.time()
                v = None if mm >= self.NO_TARGET else mm
                with self.lock:
                    self.samples.append((t, v))
                    cap = self.capture
                    if cap:
                        cap["rows"].append((t, mm))
                        if t >= cap["until"]:
                            self._finish_capture()
            except Exception as e:  # noqa: BLE001  unplugged, bus error
                dev = None
                self.state, self.error = "not connected", f"{type(e).__name__}: {e}"
                time.sleep(2)

    def summary(self, window=5.0):
        now = time.time()
        with self.lock:
            recent = [(t, v) for t, v in self.samples if now - t <= window]
            last = self.samples[-1] if self.samples else None
            cap = self.capture
        if self.state != "ok" or not recent:
            return {"state": self.state, "error": self.error, "condition": self.state}
        valid = [v for _, v in recent if v is not None]
        st = stats(valid)
        rate = len(recent) / window
        valid_pct = round(100 * len(valid) / len(recent))
        if valid_pct < 20:
            cond = "no target (nothing within ~2 m, or lens covered)"
        elif st and st["std"] > max(8, 0.04 * st["mean"]):
            cond = "noisy or moving target"
        elif valid_pct < 90:
            cond = "unstable: target near the edge of range"
        else:
            cond = "ok"
        return {
            "state": "ok", "condition": cond, "last_mm": last[1] if last else None, "rate_hz": round(rate, 1),
            "valid_pct": valid_pct, "stats": st, "window_s": window,
            "trace": [v for _, v in list(self.samples)[-200:]],
            "capturing": None if not cap else round(cap["until"] - now, 1),
        }

    def start_capture(self, seconds):
        seconds = max(1, min(120, float(seconds)))
        with self.lock:
            if self.capture:
                raise ValueError("capture already running")
            self.capture = {"until": time.time() + seconds, "rows": [], "seconds": seconds}
        return {"msg": f"capturing ToF for {seconds:g} s"}

    def _finish_capture(self):  # holds self.lock
        cap, self.capture = self.capture, None
        CAPTURES.mkdir(exist_ok=True)
        name = time.strftime("tof_%Y%m%d_%H%M%S.csv")
        t0 = cap["rows"][0][0] if cap["rows"] else 0
        lines = ["t_s,range_mm,valid"] + [f"{t - t0:.3f},{mm},{int(mm < self.NO_TARGET)}" for t, mm in cap["rows"]]
        (CAPTURES / name).write_text("\n".join(lines) + "\n")
        valid = [mm for _, mm in cap["rows"] if mm < self.NO_TARGET]
        LAST_CAPTURES.appendleft({"file": name, "kind": "tof", "samples": len(cap["rows"]), "stats": stats(valid),
                                  "valid_pct": round(100 * len(valid) / max(1, len(cap["rows"])))})


class Camera:
    """First USB camera (/dev/v4l/by-id/*index0). Runs only while the dashboard is open."""

    def __init__(self):
        self.lock = threading.Lock()
        self.jpeg = None
        self.info = {}
        self.state = "idle"
        self.error = None
        self.wanted_until = 0
        self.peak_sharp = 0

    def want(self):
        self.wanted_until = time.time() + 20

    def run(self):
        try:
            import cv2
            import numpy as np  # noqa: F401
        except Exception as e:  # noqa: BLE001
            self.state, self.error = "no driver", f"{type(e).__name__}: {e}"
            return
        while True:
            if time.time() > self.wanted_until:
                self.state = "idle (opens when the dashboard is viewed)"
                time.sleep(0.5)
                continue
            devs = sorted(glob.glob("/dev/v4l/by-id/*index0"))
            if not devs:
                self.state, self.error = "not connected", "no /dev/v4l/by-id/*index0"
                time.sleep(2)
                continue
            cap = cv2.VideoCapture(os.path.realpath(devs[0]), cv2.CAP_V4L2)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            if not cap.isOpened():
                self.state, self.error = "cannot open", devs[0]
                time.sleep(2)
                continue
            self.state, self.error = "ok", None
            self.info["device"] = devs[0].split("/")[-1]
            frames, t_fps, t_stat, t_jpg = 0, time.time(), 0, 0
            while time.time() <= self.wanted_until:
                ok, frame = cap.read()
                if not ok:
                    self.state, self.error = "read failed", "camera stopped sending frames"
                    break
                frames += 1
                now = time.time()
                if now - t_fps >= 1:
                    self.info["fps"] = round(frames / (now - t_fps), 1)
                    frames, t_fps = 0, now
                if now - t_jpg >= 0.15:
                    t_jpg = now
                    ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
                    if ok:
                        with self.lock:
                            self.jpeg = buf.tobytes()
                            self.frame = frame
                if now - t_stat >= 0.5:
                    t_stat = now
                    self._analyse(cv2, frame)
            cap.release()
            if self.state == "ok":
                self.state = "idle (opens when the dashboard is viewed)"

    def _analyse(self, cv2, frame):
        h, w = frame.shape[:2]
        gray = cv2.cvtColor(cv2.resize(frame, (320, 240)), cv2.COLOR_BGR2GRAY)
        bright = float(gray.mean())
        sharp = float(cv2.Laplacian(gray, cv2.CV_64F).var())
        clip = float((gray >= 250).mean() * 100)
        dark = float((gray <= 8).mean() * 100)
        self.peak_sharp = max(self.peak_sharp * 0.999, sharp)
        if bright < 35:
            cond = "too dark"
        elif clip > 25:
            cond = "overexposed"
        elif sharp < 40:
            cond = "blurry: turn the lens to focus"
        elif sharp < 120:
            cond = "soft focus"
        else:
            cond = "ok"
        self.info.update({"width": w, "height": h, "brightness": round(bright), "sharpness": round(sharp),
                          "peak_sharpness": round(self.peak_sharp), "clipped_pct": round(clip, 1),
                          "dark_pct": round(dark, 1), "condition": cond})

    def summary(self):
        return {"state": self.state, "error": self.error, **self.info}

    def snapshot(self):
        with self.lock:
            frame = getattr(self, "frame", None)
            jpeg = self.jpeg
        if jpeg is None:
            raise RuntimeError("no camera frame yet")
        CAPTURES.mkdir(exist_ok=True)
        name = time.strftime("cam_%Y%m%d_%H%M%S.jpg")
        (CAPTURES / name).write_bytes(jpeg)
        LAST_CAPTURES.appendleft({"file": name, "kind": "camera", **{k: self.info.get(k) for k in ("brightness", "sharpness", "condition")}})
        return {"msg": f"saved {name}", "file": name, "shape": None if frame is None else list(frame.shape)}


class CamCal:
    """Checkerboard intrinsic calibration (OpenCV calibrateCamera), like ROS camera_calibration:
    show a checkerboard (open /checkerboard full screen on a laptop), move it around in front of the
    camera; a view is kept automatically when the board is found and sits somewhere new.
    Square size only scales translations, so K and distortion need no measurement.
    Valid only for the current lens focus: re-run after turning the lens."""

    MAX_VIEWS = 30

    def __init__(self):
        self.lock = threading.Lock()
        self.active = False
        self.cols, self.rows = 9, 6  # inner corners (board of 10 x 7 squares)
        self.views = []  # corner arrays (N, 1, 2), float32
        self.size = None
        self.seen = False
        self.jpeg = None
        self.msg = ""
        self.result = None

    def start(self, cols=9, rows=6):
        with self.lock:
            if self.active:
                return {"msg": "already collecting"}
            self.cols, self.rows = int(cols), int(rows)
            self.views, self.seen, self.result, self.msg = [], False, None, "looking for the board"
            self.active = True
        threading.Thread(target=self._loop, daemon=True).start()
        return {"msg": f"collecting views of a {self.cols}x{self.rows}-corner board"}

    def stop(self):
        self.active = False
        return {"msg": f"stopped with {len(self.views)} views"}

    def _new_place(self, c):
        """Kept only if its corners are on average > 25 px away from every kept view (moved, tilted or scaled)."""
        return all(float(np.mean(np.linalg.norm(c - v, axis=2))) > 25 for v in self.views)

    def _loop(self):
        import cv2
        flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK
        last_keep = 0
        while self.active:
            CAM.want()
            with CAM.lock:
                frame = getattr(CAM, "frame", None)
            if frame is None:
                time.sleep(0.2)
                continue
            frame = frame.copy()
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            found, corners = cv2.findChessboardCorners(gray, (self.cols, self.rows), flags)
            if found:
                corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
                                           (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))
                with self.lock:
                    self.size = (gray.shape[1], gray.shape[0])
                    if len(self.views) < self.MAX_VIEWS and time.time() - last_keep > 0.7 and self._new_place(corners):
                        self.views.append(corners)
                        last_keep = time.time()
                        self.msg = f"kept view {len(self.views)}"
                    else:
                        self.msg = "board found: move or tilt it somewhere new"
            else:
                self.msg = "no board in view (whole board visible? in focus? not too much glare?)"
            self.seen = bool(found)
            for v in self.views:  # where kept views were, to show coverage
                for p in v[:: max(1, len(v) // 6)]:
                    cv2.circle(frame, tuple(int(x) for x in p[0]), 2, (0, 170, 255), -1)
            cv2.drawChessboardCorners(frame, (self.cols, self.rows), corners, found)
            ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
            if ok:
                self.jpeg = buf.tobytes()
            time.sleep(0.1)

    def coverage(self):
        """Share of a 4 x 4 grid over the image that some kept corner falls in (want most cells)."""
        if not self.views or not self.size:
            return 0
        w, h = self.size
        cells = {(int(4 * p[0][0] / w), int(4 * p[0][1] / h)) for v in self.views for p in v}
        return round(100 * len(cells) / 16)

    def solve(self):
        import cv2
        with self.lock:
            views, size = list(self.views), self.size
        if len(views) < 8:
            raise RuntimeError(f"need at least 8 views, have {len(views)}")
        obj = np.zeros((self.cols * self.rows, 3), np.float32)
        obj[:, :2] = np.mgrid[0 : self.cols, 0 : self.rows].T.reshape(-1, 2)  # unit squares
        objs = [obj] * len(views)
        rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(objs, views, size, None, None)
        per_view = []
        for o, v, r, t in zip(objs, views, rvecs, tvecs):
            proj, _ = cv2.projectPoints(o, r, t, K, dist)
            per_view.append(float(np.sqrt(np.mean(np.sum((proj - v) ** 2, axis=2)))))
        fx, fy = K[0, 0], K[1, 1]
        res = {
            "time": time.strftime("%Y-%m-%d %H:%M:%S"),
            "image_size": list(size),
            "board_inner_corners": [self.cols, self.rows],
            "views": len(views),
            "coverage_pct": self.coverage(),
            "rms_px": round(float(rms), 3),
            "worst_view_px": round(max(per_view), 3),
            "K": [[round(float(x), 3) for x in row] for row in K],
            "dist_k1_k2_p1_p2_k3": [round(float(x), 5) for x in dist.ravel()[:5]],
            "fov_deg": [round(float(2 * math.degrees(math.atan(size[0] / (2 * fx)))), 1),
                        round(float(2 * math.degrees(math.atan(size[1] / (2 * fy)))), 1)],
            "sharpness_at_calibration": CAM.info.get("sharpness"),
        }
        res["quality"] = ("good" if rms < 0.5 else "usable" if rms < 1.0 else "poor: refocus or redo with more varied views")
        c = load_calib()
        prev = c.get("camera")
        if prev and prev.get("K") and list(prev.get("image_size", [])) == list(size):
            # How well the calibration we had (e.g. the Mickey17 file) explains these same views,
            # each board pose fitted with the old K / distortion held fixed. Under ~1 px: the old one was fine.
            Kp, dp = np.array(prev["K"], float), np.array(prev["dist_k1_k2_p1_p2_k3"], float)
            errs = []
            for o, v in zip(objs, views):
                ok, r, t = cv2.solvePnP(o, v, Kp, dp)
                proj, _ = cv2.projectPoints(o, r, t, Kp, dp)
                errs.append(np.sum((proj - v) ** 2, axis=2).ravel())
            # Reprojection hides a focal-length error (the fitted board just sits nearer or farther; tested:
            # 4 % fx error -> 0.28 to 0.41 px), but that error goes 1:1 into ArUco distance. So compare K too.
            res["previous"] = {"source": prev.get("source", prev.get("time")),
                               "rms_px_on_these_views": round(float(np.sqrt(np.mean(np.concatenate(errs)))), 3),
                               "fx_fy_cx_cy": [prev["K"][0][0], prev["K"][1][1], prev["K"][0][2], prev["K"][1][2]],
                               "focal_diff_pct": round(100 * (Kp[0, 0] / K[0, 0] - 1), 1),
                               "center_shift_px": round(float(np.hypot(Kp[0, 2] - K[0, 2], Kp[1, 2] - K[1, 2])), 1)}
            c["camera_previous"] = prev
        c["camera"] = res
        save_calib(c)
        self.result, self.active = res, False
        old = res.get("previous")
        cmp = (f"; old calibration: focal length {old['focal_diff_pct']:+} % (= distance error), centre {old['center_shift_px']} px off,"
               f" {old['rms_px_on_these_views']} px on these views") if old else ""
        return {"msg": f"calibrated from {len(views)} views: RMS {res['rms_px']} px ({res['quality']}){cmp}; saved", **res}

    def status(self):
        return {"active": self.active, "views": len(self.views), "max_views": self.MAX_VIEWS, "seen": self.seen,
                "coverage_pct": self.coverage(), "msg": self.msg, "board": [self.cols, self.rows],
                "result": self.result or load_calib().get("camera")}


CHECKERBOARD_HTML = """<!doctype html><meta charset=utf-8><title>checkerboard 10x7</title>
<style>html,body{margin:0;height:100%;background:#fff}svg{width:100vw;height:100vh;display:block}</style>
<svg viewBox="-1 -1 12 9" preserveAspectRatio="xMidYMid meet">{cells}</svg>
<script>document.body.onclick=()=>document.documentElement.requestFullscreen&&document.documentElement.requestFullscreen()</script>"""


def checkerboard_page():
    cells = "".join(f'<rect x="{x}" y="{y}" width="1" height="1"/>' for y in range(7) for x in range(10) if (x + y) % 2 == 0)
    return CHECKERBOARD_HTML.replace("{cells}", cells)


class IMU08x:
    """BNO08x (GY-BNO08X) on its own I2C bus 3 (i2c-gpio overlay on GPIO23/24 = pins 16/18), address 0x4B."""

    BUS, ADDR = 3, 0x4B

    def __init__(self):
        self.lock = threading.Lock()
        self.samples = collections.deque(maxlen=600)  # (t, gx, gy, gz, ax, ay, az)
        self.state = "starting"
        self.error = None
        self.capture = None

    def run(self):
        try:
            from adafruit_bno08x import BNO_REPORT_GRAVITY, BNO_REPORT_GYROSCOPE
            from adafruit_bno08x.i2c import BNO08X_I2C
            from adafruit_extended_bus import ExtendedI2C
        except Exception as e:  # noqa: BLE001
            self.state, self.error = "no driver", f"{type(e).__name__}: {e}"
            return
        dev = None
        while True:
            try:
                if dev is None:
                    if not os.path.exists(f"/dev/i2c-{self.BUS}"):
                        raise OSError(f"/dev/i2c-{self.BUS} missing (i2c-gpio overlay)")
                    dev = BNO08X_I2C(ExtendedI2C(self.BUS), address=self.ADDR)
                    dev.enable_feature(BNO_REPORT_GYROSCOPE)
                    dev.enable_feature(BNO_REPORT_GRAVITY)
                    self.state, self.error = "ok", None
                g, a = dev.gyro, dev.gravity
                t = time.time()
                row = (t, *g, *a)
                with self.lock:
                    self.samples.append(row)
                    cap = self.capture
                    if cap:
                        cap["rows"].append(row)
                        if t >= cap["until"]:
                            self._finish_capture()
                time.sleep(0.01)
            except Exception as e:  # noqa: BLE001
                dev = None
                self.state, self.error = "not connected", f"{type(e).__name__}: {e}"
                time.sleep(2)

    def summary(self, window=3.0):
        now = time.time()
        with self.lock:
            recent = [r for r in self.samples if now - r[0] <= window]
            cap = self.capture
        if self.state != "ok" or not recent:
            return {"state": self.state, "error": self.error, "addr": f"bus {self.BUS}, 0x{self.ADDR:02X}"}
        t, gx, gy, gz, ax, ay, az = recent[-1]
        gmag = math.sqrt(ax * ax + ay * ay + az * az)
        roll = math.degrees(math.atan2(ay, az))
        pitch = math.degrees(math.atan2(-ax, math.sqrt(ay * ay + az * az)))
        rate = math.sqrt(gx * gx + gy * gy + gz * gz)
        rates = [math.sqrt(r[1] ** 2 + r[2] ** 2 + r[3] ** 2) for r in recent]
        if abs(gmag - 9.81) > 0.5:
            cond = f"gravity {gmag:.2f} m/s2: not settled / bad reading"
        elif max(rates) > 0.2:
            cond = "moving"
        else:
            cond = "ok (still)"
        return {
            "state": "ok", "addr": f"bus {self.BUS}, 0x{self.ADDR:02X}", "condition": cond,
            "gyro": [round(v, 3) for v in (gx, gy, gz)], "gravity": [round(v, 2) for v in (ax, ay, az)],
            "g_mag": round(gmag, 2), "roll_deg": round(roll, 1), "pitch_deg": round(pitch, 1),
            "rate_hz": round(len(recent) / window, 1), "gyro_max": round(max(rates), 3),
            "trace": [[round(r[1], 3), round(r[2], 3), round(r[3], 3)] for r in list(self.samples)[-200:]],
            "capturing": None if not cap else round(cap["until"] - now, 1),
        }

    def start_capture(self, seconds):
        seconds = max(1, min(120, float(seconds)))
        with self.lock:
            if self.capture:
                raise ValueError("capture already running")
            self.capture = {"until": time.time() + seconds, "rows": []}
        return {"msg": f"capturing IMU for {seconds:g} s"}

    def _finish_capture(self):  # holds self.lock
        cap, self.capture = self.capture, None
        CAPTURES.mkdir(exist_ok=True)
        name = time.strftime("imu_%Y%m%d_%H%M%S.csv")
        t0 = cap["rows"][0][0] if cap["rows"] else 0
        lines = ["t_s,gyro_x,gyro_y,gyro_z,grav_x,grav_y,grav_z"] + [f"{r[0] - t0:.3f}," + ",".join(f"{v:.4f}" for v in r[1:]) for r in cap["rows"]]
        (CAPTURES / name).write_text("\n".join(lines) + "\n")
        gz = [math.sqrt(r[1] ** 2 + r[2] ** 2 + r[3] ** 2) for r in cap["rows"]]
        LAST_CAPTURES.appendleft({"file": name, "kind": "imu", "samples": len(cap["rows"]),
                                  "gyro_std": stats(gz)["std"] if gz else None})


I2C_SLAVE = 0x0703


def i2c_present(addr, bus=1):
    """Like i2cdetect: a 1-byte read that the device ACKs."""
    try:
        fd = os.open(f"/dev/i2c-{bus}", os.O_RDWR)
    except OSError:
        return None
    try:
        fcntl.ioctl(fd, I2C_SLAVE, addr)
        os.read(fd, 1)
        return True
    except OSError:
        return False
    finally:
        os.close(fd)


LAST_CAPTURES = collections.deque(maxlen=20)
TOF = ToF()
CAM = Camera()
CAMCAL = CamCal()


# ---------- policy test hardware layer (policy_test.py) ----------

SYNC_READ, SYNC_WRITE = 0x82, 0x83
MODEL_DIRS = [Path.home() / "mickeyduck" / "models", Path.home() / "mickeyduck" / "models" / "candidates", HERE / "models"]
PICS = HERE / "policy_pics"


def sync_packet(instr, params):
    body = bytes([0xFE, len(params) + 2, instr]) + bytes(params)
    return b"\xff\xff" + body + bytes([checksum(body)])


def parse_replies(buf):
    """{id: data} from back-to-back status packets."""
    out, i = {}, 0
    while i + 4 <= len(buf):
        if buf[i] != 0xFF or buf[i + 1] != 0xFF:
            i += 1
            continue
        n = buf[i + 3]
        end = i + 4 + n
        if end > len(buf):
            break
        if checksum(buf[i + 2 : end - 1]) == buf[end - 1]:
            out[buf[i + 2]] = buf[i + 5 : end - 1]
            i = end
        else:
            i += 2
    return out


class PolicyHW:
    """Servo + IMU access for PolicyRunner. Positions per board in parallel; SYNC READ when the
    servos support it (tested on first use per bus; the protocol says only some servo series do), else one read per servo.
    Goals by SYNC WRITE (one packet per board, no reply)."""

    def __init__(self):
        from concurrent.futures import ThreadPoolExecutor

        self.pool = ThreadPoolExecutor(max_workers=3)
        self.sync_ok = {}  # port -> bool

    def _buses(self, ids):
        groups = {}
        for port, b in board_ports().items():
            for sid, _ in BOARDS.get(b, []):
                if sid in ids:
                    groups.setdefault(port, []).append(sid)
        return groups

    def _read_bus(self, port, ids):
        bus = bus_for(port)
        out = {}
        with bus.lock:
            if self.sync_ok.get(port, True):
                try:
                    bus.s.reset_input_buffer()
                    bus.s.write(sync_packet(SYNC_READ, [56, 2, *ids]))
                    bus.s.flush()
                    rep = parse_replies(bus.s.read(8 * len(ids)))
                    out = {sid: s16(d[0], d[1]) for sid, d in rep.items() if sid in ids and len(d) == 2}
                except Exception:  # noqa: BLE001
                    out = {}
                if port not in self.sync_ok:
                    self.sync_ok[port] = len(out) == len(ids)
            for sid in ids:
                if sid not in out:
                    out[sid] = bus.pos(sid)
        return out

    def read_positions(self, ids):
        futs = [self.pool.submit(self._read_bus, port, sids) for port, sids in self._buses(set(ids)).items()]
        out = {}
        for f in futs:
            out.update(f.result())
        return {sid: out.get(sid) for sid in ids}

    def write_goals(self, goals):
        for port, sids in self._buses(set(goals)).items():
            bus = bus_for(port)
            params = [42, 2]
            for sid in sids:
                v = int(goals[sid])
                params += [sid, v & 0xFF, (v >> 8) & 0xFF]
            with bus.lock:
                bus.s.write(sync_packet(SYNC_WRITE, params))
                bus.s.flush()

    def torque(self, ids, on):
        for port, sids in self._buses(set(ids)).items():
            bus = bus_for(port)
            with bus.lock:
                for sid in sids:
                    bus.write(sid, 40, [1 if on else 0])

    def limits(self, sid):
        j = load_calib().get("joints", {}).get(str(sid), {})
        return (j.get("range_min", 0), j.get("range_max", 4095))

    def all_ids(self):
        return [sid for b in board_ports().values() for sid, _ in BOARDS.get(b, [])]

    def imu(self):
        with IMU.lock:
            r = IMU.samples[-1] if IMU.samples else None
        if r is None or IMU.state != "ok":
            return 0.0, None, None
        return r[0], r[1:4], r[4:7]


def policy_id_of(name):
    for joints in BOARDS.values():
        for sid, n in joints:
            if n == name:
                return sid
    return None


def policy_models():
    out = []
    for d in MODEL_DIRS:
        if d.is_dir():
            out += [str(p) for p in sorted(d.glob("*.onnx"))]
    return out


def policy_joints_live():
    """Live angles for the joint-map table (only while the policy is idle)."""
    if POLICY.mode != "idle" or not POLICY.model:
        return {}
    table = POLICY._id_table
    raw = POLICY_HW.read_positions([sid for _, sid in table])
    mp = POLICY.mapping()
    out = {}
    for name, sid in table:
        r = raw.get(sid)
        e = {"id": sid, "raw": r}
        if r is not None and name in mp:
            _, sign, zero = mp[name]
            e["q_deg"] = round(math.degrees(sign * (r - zero) / policy_test.COUNTS_PER_RAD), 1)
        out[name] = e
    return out


POLICY_HW = PolicyHW()
POLICY = policy_test.PolicyRunner(POLICY_HW, load_calib, save_calib, CAL_LOCK)
IMU = IMU08x()


def sensors_summary():
    return {
        "tof": TOF.summary(),
        "camera": {**CAM.summary(), "cal": CAMCAL.status()},
        "imu": IMU.summary(),
        "i2c_bus": os.path.exists("/dev/i2c-1"),
    }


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
            path = self.path.split("?")[0]
            if path == "/api/info":
                return self.send(200, {"checks": checks(), "boards": BOARDS, "calib": load_calib()})
            if path == "/api/status":
                CAM.want()
                return self.send(200, do_status())
            if path == "/api/sensors":
                CAM.want()
                return self.send(200, {**sensors_summary(), "captures": list(LAST_CAPTURES)})
            if path == "/api/cam.jpg":
                CAM.want()
                with CAM.lock:
                    jpeg = CAM.jpeg
                return self.send(200, jpeg, "image/jpeg") if jpeg else self.send(503, {"error": "no frame yet"})
            if path == "/checkerboard":
                return self.send(200, checkerboard_page().encode(), "text/html; charset=utf-8")
            if path == "/api/camcal.jpg":
                CAM.want()
                jpeg = CAMCAL.jpeg if CAMCAL.active else None
                return self.send(200, jpeg, "image/jpeg") if jpeg else self.send(503, {"error": "not collecting"})
            if path == "/api/cal/status":
                return self.send(200, cal_status())
            if path == "/api/policy/status":
                return self.send(200, {**POLICY.summary(), "models": policy_models(), "sync_read": POLICY_HW.sync_ok})
            if path == "/api/policy/trace":
                try:
                    trace = POLICY.trace_snapshot()
                except ValueError as error:
                    return self.send(409, {"error": str(error)})
                return self.send(200, trace)
            if path == "/api/policy/joints":
                return self.send(200, policy_joints_live())
            if path.startswith("/policy_pics/"):
                f = PICS / os.path.basename(path)
                if f.is_file():
                    return self.send(200, f.read_bytes(), "image/jpeg")
            if path.startswith("/captures/"):
                f = CAPTURES / os.path.basename(path)
                if f.is_file():
                    return self.send(200, f.read_bytes(), "image/jpeg" if f.suffix == ".jpg" else "text/csv")
            return self.send(404, {"error": "not found"})
        except Exception as e:  # noqa: BLE001
            self.send(500, {"error": str(e)})

    def do_POST(self):
        try:
            req = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
            path = self.path
            if path == "/api/label":
                return self.send(200, do_label(req["port"], req["board"]))
            if path == "/api/hold_all":
                return self.send(200, do_hold_all(bool(req["on"])))
            if path == "/api/home/save":
                return self.send(200, do_home_save())
            if path == "/api/pose/save":
                return self.send(200, do_pose_save(req.get("name", "policy_home")))
            if path == "/api/pose/go":
                return self.send(200, do_pose_go(req.get("name", "policy_home"), req.get("seconds", 3)))
            if path == "/api/cal/stop":
                return self.send(200, cal_stop(bool(req.get("save", True)), bool(req.get("write_limits", True))))
            if path == "/api/tof/capture":
                return self.send(200, TOF.start_capture(req.get("seconds", 10)))
            if path == "/api/imu/capture":
                return self.send(200, IMU.start_capture(req.get("seconds", 10)))
            if path.startswith("/api/policy/"):
                act = path.rsplit("/", 1)[1]
                if act == "load":
                    if req["path"] not in policy_models():
                        raise ValueError("unknown model file")
                    return self.send(200, POLICY.load(req["path"], policy_id_of))
                if act == "capture_home":
                    return self.send(200, POLICY.capture_home())
                if act == "sign":
                    return self.send(200, POLICY.set_sign(req["name"], int(req["sign"])))
                if act == "nudge":
                    return self.send(200, POLICY.nudge(req["name"]))
                if act == "imu_capture":
                    return self.send(200, POLICY.capture_imu(req["which"]))
                if act == "start":
                    return self.send(200, POLICY.start(req["mode"]))
                if act == "cmd":
                    return self.send(200, POLICY.set_cmd(req.get("vx", 0), req.get("vy", 0), req.get("wz", 0),
                                                         command_token=req.get("command_token")))
                if act == "settings":
                    return self.send(200, POLICY.set_settings(**{k: v for k, v in req.items()}))
                if act == "stop":
                    return self.send(200, POLICY.stop())
                if act == "estop":
                    return self.send(200, POLICY.estop())
                return self.send(404, {"error": "not found"})
            if path == "/api/camcal/start":
                return self.send(200, CAMCAL.start(req.get("cols", 9), req.get("rows", 6)))
            if path == "/api/camcal/stop":
                return self.send(200, CAMCAL.stop())
            if path == "/api/camcal/solve":
                return self.send(200, CAMCAL.solve())
            if path == "/api/cam/snapshot":
                return self.send(200, CAM.snapshot())
            if path == "/api/cal/home":
                return self.send(200, cal_home(req["port"], req["board"]))
            if path == "/api/cal/start":
                return self.send(200, cal_start(req["port"], req["board"]))
            if path == "/api/cal/reset_limits":
                return self.send(200, cal_reset_limits(req["port"], req["board"]))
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
    threading.Thread(target=TOF.run, daemon=True).start()
    threading.Thread(target=CAM.run, daemon=True).start()
    threading.Thread(target=IMU.run, daemon=True).start()
    for d in MODEL_DIRS:  # load the official velstand policy at start, if it is there
        f = d / "velstand.onnx"
        if f.is_file():
            try:
                print(POLICY.load(str(f), policy_id_of)["msg"], flush=True)
            except Exception as e:  # noqa: BLE001
                print(f"velstand not loaded: {e}", flush=True)
            break
    print(f"bench dashboard on http://{a.host}:{a.port}", flush=True)
    ThreadingHTTPServer((a.host, a.port), H).serve_forever()


if __name__ == "__main__":
    main()
