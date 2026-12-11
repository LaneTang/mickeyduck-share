"""Thin CardRunner backend for the Pi servo dashboard policy API (no ROS).

Skills map to velocity commands on the running policy:
  walk {speed m/s, duration s}  -> vx, resent at 10 Hz (dashboard commands expire after 0.5 s)
  turn {angle rad}              -> wz open loop, duration |angle| / |wz|; gyro z integrated for the result
  stand / stop                  -> zero command (policy keeps balancing)
Self-stop: tilt > 35 deg or max_action > 1.0 for 3 samples, any dashboard fault, or policy not live.
No camera grounding: obs.tag is always unseen; the planner judges from status (and photos taken outside).
"""
import json
import math
import time
import urllib.request

from harness_result import result as primitive_result

MAX_VX = 0.10
MAX_WZ = 0.30
MAX_WALK_S = 5.0


class DashboardBackend:
    def __init__(self, base="http://100.71.225.97:8080", trace=None):
        self.base = base.rstrip("/")
        self.trace = trace  # optional open text file: one JSON line per status sample
        self.last = {"status": "idle"}

    def now(self):
        return time.monotonic()

    def _call(self, path, body=None, timeout=2.0):
        data = None if body is None else json.dumps(body).encode()
        req = urllib.request.Request(self.base + path, data=data,
                                     headers={"Content-Type": "application/json"} if data else {})
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return json.loads(resp.read())

    def status(self):
        full = self._call("/api/policy/status")
        st = full.get("status") or {}
        sample = dict(t=time.time(), mode=full.get("mode"), fault=full.get("fault"),
                      tilt_deg=st.get("tilt_deg"), max_action=st.get("max_action"), gyro=st.get("gyro"),
                      cmd=st.get("cmd"), cmd_expired=st.get("cmd_expired"), ticks=st.get("ticks"))
        if self.trace:
            self.trace.write(json.dumps(sample) + "\n")
            self.trace.flush()
        return sample

    def cmd(self, vx=0.0, vy=0.0, wz=0.0):
        return self._call("/api/policy/cmd", dict(vx=vx, vy=vy, wz=wz))

    def observe(self):
        s = self.status()
        tilt = s["tilt_deg"]
        fault = bool(s["fault"]) or s["mode"] != "live"
        last = dict(self.last, status="fault" if fault else self.last["status"])
        if fault:
            last["reason"] = s["fault"] or f"policy mode {s['mode']}"
        return dict(tag={"seen": False, "fresh": False}, tof_m=None, yaw_rad=None,
                    tilt_deg=tilt, fell=bool(tilt is not None and tilt > 45), last=last,
                    runtime_mode=s["mode"], fault=s["fault"], max_action=s["max_action"], gyro=s["gyro"],
                    cmd=s["cmd"], still_s=0.0, stillness_source="none (dashboard backend)")

    def _drive(self, vx, wz, duration, deadline):
        """Resend the command at 10 Hz; return (status, reason, yaw integrated from gyro z, samples)."""
        bad = 0
        yaw = 0.0
        n = 0
        end = min(self.now() + duration, deadline)
        prev = self.now()
        while self.now() < end:
            self.cmd(vx=vx, wz=wz)
            s = self.status()
            n += 1
            t = self.now()
            if s["gyro"]:
                yaw += float(s["gyro"][2]) * (t - prev)
            prev = t
            if s["fault"] or s["mode"] != "live":
                return "fault", s["fault"] or f"policy mode {s['mode']}", yaw, n
            tilt, act = s["tilt_deg"] or 0, s["max_action"] or 0
            bad = bad + 1 if (tilt > 35 or act > 1.0) else 0
            if bad >= 3:
                self._call("/api/policy/stop", {})
                return "fault", f"self-stop: tilt {tilt} max_action {act}", yaw, n
            time.sleep(max(0.0, 0.1 - (self.now() - t)))
        return "success", "", yaw, n

    def execute(self, action, timeout=30):
        name, args = action["name"], action.get("args", {})
        deadline = self.now() + timeout
        try:
            if name in ("stop", "stand"):
                status, reason, yaw, n = self._drive(0.0, 0.0, 1.0, deadline)
            elif name == "walk":
                vx = max(-MAX_VX, min(MAX_VX, float(args.get("speed", 0))))
                dur = max(0.0, min(MAX_WALK_S, float(args.get("duration", 0))))
                status, reason, yaw, n = self._drive(vx, 0.0, dur, deadline)
                if status == "success":
                    self._drive(0.0, 0.0, 0.5, deadline)
            elif name == "turn":
                angle = float(args.get("angle", 0))
                wz = math.copysign(MAX_WZ, angle) if angle else 0.0
                status, reason, yaw, n = self._drive(0.0, wz, abs(angle) / MAX_WZ, deadline)
                if status == "success":
                    self._drive(0.0, 0.0, 0.5, deadline)
            else:
                self.last = primitive_result("rejected", reason=f"{name} not supported on dashboard backend")
                return self.last
        except OSError as exc:
            self.last = primitive_result("fault", reason=f"dashboard unreachable: {exc}")
            return self.last
        s = self.status()
        self.last = primitive_result(status, delta_yaw_rad=yaw, tilt_deg=s["tilt_deg"], reason=reason,
                                     fell=bool(s["tilt_deg"] and s["tilt_deg"] > 45), samples=n,
                                     max_action=s["max_action"])
        return self.last

    def stop(self):
        try:
            self.cmd(0.0, 0.0, 0.0)
        except OSError:
            pass
        return {"status": "cancelled"}

    def close(self):
        self.stop()
