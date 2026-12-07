"""Primitive executor v2 for the desk-ArUco task (TASK_DESK_ARUCO.md). Sensors only, no ground truth.

Runs at the control rate (50 Hz). Each tick: read sensors -> update tag estimate -> state machine ->
command(vx, vy, wz, head). Only turn + forward are used (sidestepping is weak).

States: SEARCH -> APPROACH (via a pre-goal on the tag's centre line) -> ALIGN -> DONE, FAIL.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from perception import CameraKinematics, TagDetector, tag_in_trunk


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def rot2(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


@dataclass
class ExecCfg:
    goal_gap: float = 0.185         # mouth_tip to tag plane; spec target 0.20, done-tolerance makes it stop ~2 cm early
    mouth_ahead: float = 0.04       # mouth_tip ahead of the trunk origin (from the MJCF, ~0.036)
    lookahead: float = 0.12         # aim point on the tag centre line, this far ahead of the duck's projection
    keep_in_view: float = math.radians(35)  # steer so the tag stays within this of the camera axis (tighter when close)
    half_fov_x: float = math.radians(44)
    tag_half_w: float = 0.14        # half paper width + margin, m
    backup_dist: float = 0.45       # lost tag closer than this: back up while searching
    backup_vx: float = -0.10
    pos_tol: float = 0.035          # done when the trunk is this close to the goal (along the normal) ...
    head_tol: float = math.radians(8)   # ... and facing the tag this well
    vx_max: float = 0.30
    wz_max: float = 0.8
    k_v: float = 1.0
    k_w: float = 1.8
    turn_first: float = math.radians(35)  # no forward speed if the bearing error is larger
    search_wz: float = 0.6
    lost_s: float = 2.0             # tag unseen this long -> SEARCH (odometry carries the estimate meanwhile)
    vx_min_move: float = 0.06       # smaller forward commands make the policy stand still
    settle_done_s: float = 2.0      # within settle_tol but not moving this long -> DONE
    settle_tol: float = 0.06
    speed_scale: float = 0.65       # achieved/commanded forward speed (measured, probe_turn) for odometry
    tof_stop: float = 0.12          # stop forward motion if the centre ToF zones read closer than this
    head_pitch_far: float = 0.25    # default look-down (+ = down): keeps the tag's lower edge in view while turning
    head_pitch_near: float = 0.35   # look down further near the tag
    timeout_s: float = 60.0
    track_gain: float = 0.25        # look(): head pan/tilt step toward the tag per detection (fraction of angle error)
    head_yaw_max: float = 0.7       # rad, + = look left
    head_pitch_range: tuple = (0.0, 0.5)
    stale_close_s: float = 0.3      # within close_dist, don't walk forward on a tag estimate older than this
    close_dist: float = 0.45
    lat_tol: float = 0.035          # off the centre line more than this at the goal -> BACKOFF and re-approach
    backoff_s: float = 2.0


@dataclass
class ExecState:
    state: str = "SEARCH"
    tag_seen_t: float = -1e9
    tag_p: np.ndarray | None = None     # tag centre, odom frame (x, y)
    tag_n: np.ndarray | None = None     # tag outward normal, odom frame (unit, xy)
    odom: np.ndarray = field(default_factory=lambda: np.zeros(2))   # dead-reckoned position
    search_turned: float = 0.0
    search_dir: float = 1.0
    last_dist: float = 9.0
    head_pitch: float = 0.25
    head_yaw: float = 0.0
    align_t: float = 0.0
    backoff_t: float = 0.0
    last_yaw: float | None = None
    detections: int = 0
    log: list = field(default_factory=list)


class Executor:
    def __init__(self, K, D, dictionary, marker_size, tag_id=1, cfg: ExecCfg | None = None):
        self.cfg = cfg or ExecCfg()
        self.det = TagDetector(K, D, dictionary, marker_size, tag_id)
        self.kin = CameraKinematics()
        self.s = ExecState()
        self._cmd = (0.0, 0.0, 0.0)
        self._head = (0.0, 0.0, 0.0, 0.0)

    # --- estimation (odom frame = IMU yaw frame, origin at start, x/y on the desk) ---
    def _update(self, sen):
        c, s = self.cfg, self.s
        yaw = yaw_of(sen.imu_quat)
        if s.last_yaw is not None:
            s.search_turned += abs(wrap(yaw - s.last_yaw)) if s.state == "SEARCH" else 0.0
            # odometry from the commanded forward speed (scaled by what the policy achieves)
            s.odom += rot2(yaw) @ np.array([self._cmd[0] * c.speed_scale * 0.02, 0.0])
        s.last_yaw = yaw
        if sen.image is not None:
            obs = self.det.detect(sen.image, sen.image_t)
            if obs is not None and obs.reproj_px < 2.0:
                R_tc, p_tc = self.kin.cam_in_trunk(sen.joint_pos, sen.joint_names)
                p, n = tag_in_trunk(obs, R_tc, p_tc)
                n2 = n[:2] / max(np.linalg.norm(n[:2]), 1e-6)
                s.tag_p = s.odom + rot2(yaw) @ p[:2]
                s.tag_n = rot2(yaw) @ n2
                s.tag_seen_t = sen.t
                s.detections += 1
                # look(): pan/tilt so the tag moves toward the image centre (OpenCV: x right, y down).
                # Frozen once DONE: head motion while standing makes the body creep.
                if s.state == "DONE":
                    return yaw
                ex = math.atan2(obs.p_cam[0], obs.p_cam[2])
                ey = math.atan2(obs.p_cam[1], obs.p_cam[2])
                s.head_yaw = float(np.clip(s.head_yaw - c.track_gain * ex, -c.head_yaw_max, c.head_yaw_max))
                s.head_pitch = float(np.clip(s.head_pitch + c.track_gain * ey, *c.head_pitch_range))
        return yaw

    def _body(self, v_odom, yaw):
        return rot2(-yaw) @ (v_odom - self.s.odom)

    # --- control ---
    def step(self, sen):
        c, s = self.cfg, self.s
        yaw = self._update(sen)
        seen_recently = sen.t - s.tag_seen_t < c.lost_s
        tof_c = float(np.min(sen.tof[2:6, 2:6])) if np.isfinite(sen.tof[2:6, 2:6]).any() else math.inf

        if sen.t > c.timeout_s:
            s.state = "FAIL"
        if s.state == "FAIL":
            return self._out(0, 0, 0, 0.0)

        if s.state != "SEARCH" and not seen_recently:
            s.state, s.search_turned = "SEARCH", 0.0
            if s.tag_p is not None:  # turn toward where the tag was last seen
                b = self._body(s.tag_p, yaw)
                s.search_dir = 1.0 if math.atan2(b[1], b[0]) >= 0 else -1.0
                s.last_dist = float(np.linalg.norm(b))
        if s.state == "SEARCH":
            if seen_recently and s.tag_p is not None:
                s.state = "APPROACH"
            elif s.search_turned > 2.2 * math.pi:
                s.state = "FAIL"
                return self._out(0, 0, 0, c.head_pitch_far)
            else:
                if s.last_dist < c.backup_dist:  # too close for the tag to fit in view: step back while turning
                    s.last_dist = float(np.linalg.norm(self._body(s.tag_p, yaw)))
                    return self._out(c.backup_vx, 0, 0.5 * s.search_dir * c.search_wz, c.head_pitch_near)
                return self._out(0, 0, s.search_dir * c.search_wz, c.head_pitch_far)

        # Geometry. Tag frame: x along the outward normal, y lateral.
        goal_dist = c.goal_gap + c.mouth_ahead
        goal_o = s.tag_p + s.tag_n * goal_dist
        duck_in_tag = rot2(-math.atan2(s.tag_n[1], s.tag_n[0])) @ (s.odom - s.tag_p)
        along = float(duck_in_tag[0])
        tag_b = self._body(s.tag_p, yaw)
        dist_tag = float(np.linalg.norm(tag_b))
        bearing_tag = math.atan2(tag_b[1], tag_b[0])
        head_pitch = c.head_pitch_far + (c.head_pitch_near - c.head_pitch_far) * float(np.clip((0.6 - dist_tag) / 0.3, 0.0, 1.0))
        face_err = wrap(math.atan2(-s.tag_n[1], -s.tag_n[0]) - yaw)  # heading error to face the tag

        if s.state == "APPROACH":
            # Carrot on the centre line, between the duck and the goal: converges onto the line while closing in.
            aim_o = s.tag_p + s.tag_n * max(goal_dist, along - c.lookahead)
            tgt = self._body(aim_o, yaw)
            goal_b = self._body(goal_o, yaw)
            rho_goal = float(np.linalg.norm(goal_b))
            if rho_goal < 0.06:
                s.state, s.align_t = "ALIGN", 0.0
            else:
                alpha = math.atan2(tgt[1], tgt[0])
                # keep the tag in view: heading may not leave the tag by more than keep_in_view
                keep = min(c.keep_in_view, max(math.radians(8), c.half_fov_x - math.atan2(c.tag_half_w, max(dist_tag, 0.05)) - math.radians(5)))
                alpha = float(np.clip(alpha, bearing_tag - keep, bearing_tag + keep))
                wz = float(np.clip(c.k_w * alpha, -c.wz_max, c.wz_max))
                if abs(alpha) > c.turn_first:
                    vx = 0.0
                else:
                    vx = float(np.clip(c.k_v * rho_goal * math.cos(alpha), c.vx_min_move, c.vx_max))
                if tof_c < c.tof_stop:
                    vx = 0.0
                if dist_tag < c.close_dist and sen.t - s.tag_seen_t > c.stale_close_s:
                    vx = 0.0  # close and not seeing the tag: don't walk forward blind
                return self._out(vx, 0, wz, head_pitch)

        lat = float(duck_in_tag[1])
        if s.state == "DONE":  # hold; re-align if we drifted out of tolerance
            g = self._body(goal_o, yaw)
            if abs(g[0]) > 0.06 or abs(face_err) > math.radians(15) or abs(lat) > 0.05:
                s.state, s.align_t = "ALIGN", 0.0
            return self._out(0, 0, 0, s.head_pitch)
        if s.state == "BACKOFF":
            s.backoff_t += 0.02
            if s.backoff_t > c.backoff_s:
                s.state = "APPROACH"
            wz = float(np.clip(c.k_w * face_err, -0.5, 0.5))
            return self._out(c.backup_vx, 0, wz, head_pitch)

        if s.state == "ALIGN":
            tgt = self._body(goal_o, yaw)
            if abs(lat) > c.lat_tol:
                s.state, s.backoff_t = "BACKOFF", 0.0
                return self._out(0, 0, 0, head_pitch)
            if float(np.linalg.norm(tgt)) > 0.12:
                s.state = "APPROACH"
                return self._out(0, 0, 0, head_pitch)
            s.align_t += 0.02
            err_x = float(tgt[0])
            close = abs(err_x) < c.pos_tol and abs(face_err) < c.head_tol
            settled = s.align_t > c.settle_done_s and abs(err_x) < c.settle_tol and abs(face_err) < math.radians(12)
            if close or settled:
                s.state = "DONE"
                return self._out(0, 0, 0, head_pitch)
            wz = float(np.clip(c.k_w * face_err, -0.5, 0.5))
            if abs(face_err) < math.radians(20) and abs(err_x) >= c.pos_tol:
                vx = math.copysign(c.vx_min_move, err_x)
            else:
                vx = 0.0
            if tof_c < c.tof_stop:
                vx = min(vx, 0.0)
            return self._out(vx, 0, wz, head_pitch)

        return self._out(0, 0, 0, 0.0)

    def _out(self, vx, vy, wz, head_pitch):
        """head_pitch argument is the fallback look-down used when the tag is not being tracked."""
        s = self.s
        if s.state == "SEARCH" or s.state == "FAIL":
            s.head_yaw *= 0.95  # recentre the head; the body does the searching
            s.head_pitch += 0.05 * (head_pitch - s.head_pitch)
        self._cmd = (vx, vy, wz)
        self._head = (0.0, s.head_pitch, s.head_yaw, 0.0)
        return self._cmd, self._head
