# Copyright (c) 2025-present WATonomous. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Privileged scoring and a compact, repeatable trace. No results flow into control."""

import hashlib
import math

import numpy as np

from .sensing import rotation
from .types import Body, Frame


def footprint(b: Body):
    p = b.pose
    return (
        np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]]) * [b.length / 2, b.width / 2]
    ) @ rotation(p.yaw).T + [p.x, p.y]


def clearance(a: Body, b: Body) -> float:
    """Separation in metres between oriented rectangles. Touch counts as contact."""
    pa, pb = footprint(a), footprint(b)
    axes = np.concatenate([rotation(obj.pose.yaw) for obj in (a, b)], axis=1)
    u, v = pa @ axes, pb @ axes
    separated = (u.max(axis=0) < v.min(axis=0)) | (v.max(axis=0) < u.min(axis=0))
    if not separated.any():
        return 0.0

    def corner_dist(vertices, box):
        xy = (vertices - [box.pose.x, box.pose.y]) @ rotation(box.pose.yaw)
        delta = (np.abs(xy) - [box.length / 2, box.width / 2]).clip(min=0)
        return float(np.linalg.norm(delta, axis=1).min())

    return min(corner_dist(pa, b), corner_dist(pb, a))


class Score:
    def __init__(self, scenario):
        self.s = scenario
        self.nearest = {}
        self.contacts = {}
        self.progress = 0.0
        self.previous_s = None
        self.end_speed = 0.0
        self.cross_track = self.pose_drift = self.peak_decel = self.peak_jerk = 0.0
        self.accel = None
        self.scans = 0
        self.images = 0
        self.yield_t = None
        self.scan_hash = hashlib.sha256()
        self.state_hash = hashlib.sha256()
        self.samples = 0
        self.delays = []

    def add(self, f: Frame):
        self.samples += 1
        p = f.ego
        ego = Body("ego", "car", p, 4.2, 1.8, 1.6)
        for b in f.bodies:
            # Bounding circles can reject pairs too far to improve the current minimum.
            best = self.nearest.get(b.id, math.inf)
            if math.hypot(b.pose.x - p.x, b.pose.y - p.y) > best + 2.29 + 0.5 * math.hypot(
                b.width, b.length
            ):
                continue
            gap = clearance(ego, b)
            self.nearest[b.id] = min(best, gap)
            if gap == 0:
                self.contacts.setdefault(b.id, f.time_ns)
        if f.scan is not None:
            self.scan_hash.update(f.scan.points.tobytes())
            self.scans += 1
            self.delays.append((f.time_ns - f.scan.time_ns) / 1e6)
        self.images += len(f.images)
        s, d = self.s.route.project(p.x, p.y)
        if self.previous_s is not None:
            self.progress += self.s.route.difference(s, self.previous_s)
        self.previous_s = s
        self.end_speed = p.speed
        self.cross_track = max(self.cross_track, abs(d))
        self.pose_drift = max(self.pose_drift, math.hypot(f.estimate.x - p.x, f.estimate.y - p.y))
        self.peak_decel = max(self.peak_decel, -f.imu.accel)
        if self.accel is not None:
            self.peak_jerk = max(self.peak_jerk, abs(f.imu.accel - self.accel) * 60)
        self.accel = f.imu.accel
        if self.yield_t is None and f.plan.reason == "yield":
            self.yield_t = f.time_ns
        self.state_hash.update(
            np.array(
                [p.x, p.y, p.yaw, p.speed, f.command.speed, f.command.steer], dtype="<f8"
            ).tobytes()
        )

    def result(self):
        return {
            "scenario": self.s.name,
            "seed": self.s.seed,
            "steps": self.samples - 1,
            "seconds": (self.samples - 1) / 60,
            "progress_m": round(self.progress, 4),
            "cross_track_max_m": round(self.cross_track, 4),
            "pose_error_max_m": round(self.pose_drift, 6),
            "terminal_speed_mps": round(self.end_speed, 4),
            "peak_decel_mps2": round(self.peak_decel, 4),
            "peak_jerk_mps3": round(self.peak_jerk, 4),
            "minimum_clearance_m": {k: round(v, 4) for k, v in self.nearest.items()},
            "contacts_ns": self.contacts,
            "first_yield_ns": self.yield_t,
            "lidar_scans": self.scans,
            "images": self.images,
            "max_scan_age_ms": round(max(self.delays, default=0), 4),
            "motion_sha256": self.state_hash.hexdigest(),
            "lidar_sha256": self.scan_hash.hexdigest(),
        }
