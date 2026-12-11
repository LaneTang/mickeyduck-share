"""Independent desk-task scoring. Never exposed to the primitive planner."""
import math


class DeskScore:
    def __init__(self, tag_x=.55, tag_y=0., tag_yaw=0.):
        self.tag_pose = (tag_x, tag_y, tag_yaw)
        self.still_since = None
        self.failure = None
        self.success = False
        self.metrics = {}

    def update(self, truth):
        tx, ty, yaw = getattr(truth, "tag_pose", self.tag_pose)
        c, s = math.cos(yaw), math.sin(yaw)
        distance = c*(tx-float(truth.mouth_tip[0])) + s*(ty-float(truth.mouth_tip[1]))
        lateral = abs(-s*(float(truth.trunk_pos[0])-tx) + c*(float(truth.trunk_pos[1])-ty))
        heading = abs(math.atan2(math.sin(truth.yaw-yaw), math.cos(truth.yaw-yaw)))
        if truth.fell:
            self.failure = "fell"
        elif truth.touched_tag:
            self.failure = "touched_tag"
        elif max(abs(float(truth.trunk_pos[0])), abs(float(truth.trunk_pos[1]))) > .75:
            self.failure = "left_desk"
        good = .15 <= distance <= .25 and lateral <= .05 and heading <= math.radians(15) and truth.speed < .03
        if not good:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = truth.t
        self.success = bool(not self.failure and self.still_since is not None and truth.t-self.still_since >= 2 and truth.t <= 60)
        self.metrics = dict(final_range_m=distance, final_lateral_m=lateral, final_heading_rad=heading,
                            still_s=0 if self.still_since is None else truth.t-self.still_since)
