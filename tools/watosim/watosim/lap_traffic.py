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
"""Optional two-way lane traffic and a separate return-only following policy."""

from __future__ import annotations

import math

import numpy as np

from .dynamics import stamp
from .fleet import FLEET
from .gap_control import GapControl
from .sensing import rotation


class RingTraffic:
    """Eight cars move on the two periodic offsets at 20 Hz."""

    def __init__(self, road, start, direction, stop_s):
        self.road = road
        self.direction = direction * np.repeat([1, -1], 4)
        self.offsets = -self.direction * road.width / 2
        self.s = (
            start
            + direction * (np.tile(np.arange(4), 2) * road.length / 4 + np.repeat([16.0, 45.0], 4))
        ) % road.length
        self.cruise = np.repeat([5.8, 6.8], 4)
        self.speed = np.zeros(8)
        self.travel = np.zeros(8)
        self.wait = np.zeros(8, int)
        self.stops = np.sort(
            ((stop_s[None, :] - self.s[:, None]) * self.direction[:, None] - 3) % road.length,
            axis=1,
        )
        self.actors = []
        for i, name in enumerate(("sedan", "van", "suv", "sedan", "suv", "sedan", "van", "sedan")):
            spec = FLEET[name]
            length, width, height = spec["size"]
            self.actors.append(
                {
                    "kind": "car",
                    "model": name,
                    "color": spec["color"],
                    "length": length,
                    "width": width,
                    "height": height,
                    "id": f"road-{i + 1}",
                }
            )
        self._pose(self.speed)

    def _pose(self, previous):
        positions = self.road.sample(self.s, self.offsets)
        ahead = self.road.sample(self.s + self.direction * 0.5, self.offsets)
        yaw = np.arctan2(*(ahead - positions)[:, :2].T[::-1])
        for i, a in enumerate(self.actors):
            x, y, z = positions[i]
            a.update(
                x=float(x),
                y=float(y),
                z=float(z),
                yaw=float(yaw[i]),
                speed=float(self.speed[i]),
                brake=bool(self.speed[i] < 0.1 or self.speed[i] < previous[i] - 0.005),
                phase=float(self.travel[i] / FLEET[a["model"]]["radius"] % math.tau),
            )

    def advance(self, station, lateral):
        # Actor policy only. The ego controller has no access to these gaps.
        distances = (
            (self.s[None, :] - self.s[:, None]) * self.direction[:, None]
        ) % self.road.length
        distances[(self.direction[:, None] != self.direction[None, :]) | np.eye(8, dtype=bool)] = (
            np.inf
        )
        front = distances.min(axis=1)
        ahead = ((station - self.s) * self.direction) % self.road.length
        front = np.minimum(front, np.where(abs(lateral - self.offsets) < 1.95, ahead, np.inf))
        remaining = np.maximum(self.stops[:, 0] - self.travel, 0)
        target = np.minimum(
            self.cruise, np.minimum(np.sqrt(3.8 * remaining), np.maximum(0, (front - 8) * 0.55))
        )
        previous = self.speed
        self.speed = previous + np.clip(target - previous, -0.23, 0.1)
        ds = np.minimum(remaining, self.speed * 0.05)
        self.travel += ds
        self.s = (self.s + ds * self.direction) % self.road.length
        self.wait = np.where((remaining < 1e-5) & (self.speed < 0.05), self.wait + 1, 0)
        ready = self.wait >= 18
        self.stops[ready, 0] += self.road.length
        self.stops[ready] = np.sort(self.stops[ready], axis=1)
        self.wait[ready] = 0
        self._pose(previous)


def corridor_range(road, pose, station, direction, points):
    """First compact group of raised returns in the next 32 m of our lane."""
    take = (points[:, 0] > 1.8) & (points[:, 0] < 34) & (abs(points[:, 1]) < 17)
    cloud = points[take, :3]
    if len(cloud) < 5:
        return None
    xy = cloud[:, :2] @ rotation(pose.yaw).T + [pose.x, pose.y]
    s, d = road.project(xy)
    forward = (direction * (s - station)) % road.length
    lane = (forward > 2) & (forward < 32) & (abs(d + direction * road.width / 2) < 1.05)
    if lane.sum() < 5:
        return None
    height = road.sample(
        station, np.clip(road.project([pose.x, pose.y])[1], -road.width, road.width)
    )[2]
    dz = cloud[lane, 2] + height - road.sample(s[lane], d[lane])[:, 2]
    ranges = np.sort(forward[lane][(dz > 0.3) & (dz < 2.25)])
    groups = np.flatnonzero(ranges[4:] - ranges[:-4] < 0.75)
    return float(ranges[groups[0]]) if len(groups) else None


class ReturnFollower:
    def __init__(self):
        self.control = GapControl()
        self.near = self.minimum = None
        self.action = "follow lane"
        self.frames = self.limited = 0

    def observe(self, tick, road, pose, station, direction, progress, points):
        self.frames += 1
        self.near = corridor_range(road, pose, station, direction, points)
        if self.near is not None:
            self.minimum = min(self.minimum or math.inf, self.near)
        self.control.observe(stamp(tick), None if self.near is None else self.near + progress)

    def target(self, pose, cruise):
        speed, self.action = self.control.plan(pose, self.near, cruise)
        self.limited += int(speed < cruise)
        return speed

    def report(self):
        return {
            "gap": None if self.near is None else self.near - 2.06,
            "minimum": None if self.minimum is None else self.minimum - 2.06,
            "action": self.action,
            "scans": self.frames,
            "limited_s": self.limited * 0.05,
            "resumes": self.control.resumes,
        }
