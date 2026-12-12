"""Thin CardRunner backend for the Pi servo dashboard policy API (no ROS).

Skills map to velocity commands on the running policy:
  walk {speed m/s, duration s}  -> vx, resent at 10 Hz (dashboard commands expire after 0.5 s)
  turn {angle rad}              -> wz open loop, duration |angle| / |wz|; gyro z integrated for the result
  stand / stop                  -> zero command (policy keeps balancing)
Self-stop: tilt > 35 deg or max_action > 1.0 for 3 samples, any dashboard fault, or policy not live.
Tag grounding (optional, tag_id given): GET /api/cam.jpg, OpenCV ArUco + solvePnP in the CAMERA frame only
(no head kinematics, head assumed at HOME looking forward). Planar frame: x forward = cv z, y left = -cv x.
"""
import json
import math
import time
import urllib.request

from harness_result import result as primitive_result

MAX_VX = 0.10
MAX_WZ = 0.30
MAX_WALK_S = 5.0


class CamTag:
    def __init__(self, tag_id=1, standoff=0.2, rot=0, save_dir=None, marker_size=None):
        import cv2
        import numpy as np
        import yaml
        from pathlib import Path
        share = Path(__file__).resolve().parents[1] / "config/camera_aruco"
        cam = yaml.safe_load((share / "camera_intrinsics.yaml").read_text())
        cfg = yaml.safe_load((share / "aruco_config.yaml").read_text())
        self.cv2, self.np = cv2, np
        self.K = np.array(cam["camera_matrix"]["data"], float).reshape(3, 3)
        self.D = np.array(cam["distortion_coefficients"]["data"], float)
        h = float(marker_size or cfg["marker_size"]) / 2
        self.obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], float)
        self.bias = float(cfg.get("real_distance_bias_m", 0))
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, cfg["dictionary"]))
        if hasattr(cv2.aruco, "ArucoDetector"):
            self.detect = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters()).detectMarkers
        else:  # OpenCV < 4.7 (Pi runtime image)
            params = cv2.aruco.DetectorParameters_create()
            self.detect = lambda gray: cv2.aruco.detectMarkers(gray, dictionary, parameters=params)
        self.tag_id, self.standoff, self.rot, self.save_dir, self.n = tag_id, standoff, rot, save_dir, 0

    def __call__(self, jpeg):
        cv2, np = self.cv2, self.np
        img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return {"seen": False, "fresh": False, "error": "bad frame"}
        self.n += 1
        if self.save_dir:  # saved upright for viewing; detection uses the raw image (intrinsics match it)
            view = img if not self.rot else cv2.rotate(img, {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180,
                                                            270: cv2.ROTATE_90_COUNTERCLOCKWISE}[self.rot])
            cv2.imwrite(str(self.save_dir / f"frame_{self.n:03d}.jpg"), view)
        corners, ids, _ = self.detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        if ids is None or self.tag_id not in ids.ravel():
            return {"seen": False, "fresh": True, "frame": self.n, "ids": [] if ids is None else ids.ravel().tolist()}
        c = corners[list(ids.ravel()).index(self.tag_id)].reshape(4, 2).astype(float)
        ok, rvec, tvec = cv2.solvePnP(self.obj, c, self.K, self.D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            return {"seen": False, "fresh": True, "frame": self.n}
        p = tvec.ravel()
        p = p * max(0.0, 1 - self.bias / float(np.linalg.norm(p)))
        n = cv2.Rodrigues(rvec)[0][:, 2]                      # out of the tag face, toward the camera
        # planar: x fwd = cv z; y left depends on camera roll (rot = image rotation that makes it upright)
        left = {0: lambda v: -v[0], 270: lambda v: v[1], 90: lambda v: -v[1], 180: lambda v: v[0]}[self.rot]
        P = np.array([p[2], left(p)])
        N = np.array([n[2], left(n)])
        N = N / (np.linalg.norm(N) or 1)
        goal = P + N * self.standoff                           # stand standoff in front of the tag face
        tangent = np.array([-N[1], N[0]])
        return dict(seen=True, fresh=True, frame=self.n, range_m=float(np.linalg.norm(P)),
                    bearing_rad=float(math.atan2(P[1], P[0])),
                    plane_dist_m=float(abs(np.dot(P, N))), lateral_m=float(np.dot(-P, tangent)),
                    normal_yaw_rad=float(math.atan2(-N[1], -N[0])),
                    goal_x_m=float(goal[0]), goal_y_m=float(goal[1]), center_px=c.mean(0).round(1).tolist())


class DashboardBackend:
    def __init__(self, base="http://100.71.225.97:8080", trace=None, tag=None):
        self.base = base.rstrip("/")
        self.trace = trace  # optional open text file: one JSON line per status sample
        self.tag = tag      # CamTag or None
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
        tag = {"seen": False, "fresh": False}
        if self.tag:
            try:
                req = urllib.request.urlopen(self.base + "/api/cam.jpg", timeout=3)
                tag = self.tag(req.read())
            except OSError as exc:
                tag = {"seen": False, "fresh": False, "error": str(exc)}
            if self.trace:
                self.trace.write(json.dumps({"t": time.time(), "tag": tag}) + "\n")
                self.trace.flush()
        return dict(tag=tag, tof_m=None, yaw_rad=None,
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
