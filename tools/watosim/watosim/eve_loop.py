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
"""Closed-loop policy for the isolated EVE integration.

Only actuator messages from the selected EVE controller are eligible. Input stamps are ROS
simulation time. A late delivery cannot make a stale measurement fresh.
"""

from __future__ import annotations

import math
from collections import Counter

from .types import Command, Pose

STOP = Command(0.0, 0.0)
MPC = "/action/mpc_controller_node"
COMMAND = "/action/ackermann"
# Allow two or more publication intervals, including callback scheduling.
EXPIRY_MS = {
    "segmentation": 400,
    "detections": 500,
    "tracks": 500,
    "liso": 400,
    "odometry": 250,
    "predictions": 500,
    "objects": 500,
    "context": 600,
    "costmap": 500,
    "behaviour": 450,
    "path": 1000,
    "trajectory": 600,
    "solution": 300,
    "command": 200,
}


def in_tile(spawn, pose):
    """Convert an Eidos odom-frame estimate into the static survey frame."""
    c, s = math.cos(spawn.yaw), math.sin(spawn.yaw)
    return Pose(
        spawn.x + c * pose.x - s * pose.y,
        spawn.y + s * pose.x + c * pose.y,
        spawn.yaw + pose.yaw,
        pose.speed,
    )


def in_map(spawn, x, y):
    c, s = math.cos(spawn.yaw), math.sin(spawn.yaw)
    a, b = x - spawn.x, y - spawn.y
    return c * a + s * b, c * b - s * a


class Gate:
    def __init__(self, controller="mpc"):
        self.authority = {"mpc": MPC, "pure-pursuit": "/action/pure_pursuit_node"}[controller]
        self.stamps = {}
        self.counts = Counter()
        self.rejected = Counter()
        self.mode = "standby"
        self.route = False
        self.request = STOP
        self.publishers = []
        self.motion = 0
        self.applied = 0
        self.reasons = Counter()

    def observe(self, key, stamp, now, valid=True):
        if stamp <= 0 or stamp > now or stamp < self.stamps.get(key, 0) or not valid:
            self.rejected[key] += 1
            if stamp >= self.stamps.get(key, 0):
                self.stamps.pop(key, None)
            return False
        self.stamps[key] = stamp
        self.counts[key] += 1
        return True

    def receive(self, stamp, now, speed, steer):
        valid = 0 <= speed <= 13 and abs(steer) <= 0.65
        if self.observe("command", stamp, now, valid):
            self.request = Command(speed, steer)

    def reason(self, now):
        if self.publishers != [self.authority]:
            return "controller identity"
        if self.counts["liso"] < 2:
            return "lidar localization"
        if not self.route:
            return "route"
        if self.mode not in ("follow route", "follow lane", "lane_following"):
            return "behaviour hold"
        for key, timeout in EXPIRY_MS.items():
            stamp = self.stamps.get(key)
            if stamp is None or not 0 <= now - stamp <= timeout * 1_000_000:
                return key
        return ""

    def command(self, now):
        reason = self.reason(now)
        if reason:
            self.reasons[reason] += 1
            return STOP, reason
        self.applied += 1
        self.motion += int(self.request.speed > 0.01)
        return self.request, ""


def sensor_scan(scan, seed, stamp_ns):
    """Return XYZI in the body frame with 1 cm independent radial range noise.

    A stationary warmup repeatedly sees the same geometry. Use a distinct,
    reproducible measurement for each ROS exposure, including pre-roll.
    """
    import numpy as np

    from .tile_lidar import HEIGHT

    rng = np.random.default_rng([seed, stamp_ns])
    cloud = scan.points.copy()
    direction = cloud[:, :3].copy()
    direction[:, 2] -= HEIGHT
    ranges = np.linalg.norm(direction, axis=1)
    noise = rng.normal(0.0, 0.01, len(cloud))
    cloud[:, :3] += direction * (noise / np.maximum(ranges, 0.12))[:, None]
    return cloud
