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
"""Longitudinal control derived only from corridor returns and observed ego motion."""

import math
from collections import deque

import numpy as np


def _stopping_distance(speed, lead=0.0):
    closing = max(speed - lead, 0.0)
    return 6.1 + 0.32 * speed + closing * closing / 8.8


class GapControl:
    def __init__(self):
        self.hits = deque(maxlen=7)
        self.last_ns = -1
        self.empty = 0
        self.clear_ns = -1
        self.clear_scans = 0
        self.holding = False
        self.stopped = False
        self.rest_ns = None
        self.leader_speed = 0.0
        self.resumes = 0
        self.side_history = deque(maxlen=4)
        self.entry_x = None

    def confirmed_clear(self, stamp_ns, clear):
        """Require seven consecutive fresh scans, even when replanning at 60 Hz."""
        if not clear or stamp_ns - self.clear_ns > 250_000_000:
            self.clear_scans = 0
        if stamp_ns > self.clear_ns:
            self.clear_ns = stamp_ns
            if clear:
                self.clear_scans += 1
        return self.clear_scans >= 7

    def observe_sides(self, stamp_ns, ego, points, heights, path):
        """Estimate lateral approach from compact off-path returns in world coordinates.

        Use the leading edge of each cluster and associate by side and longitudinal
        position. Neither actor labels nor future states enter the controller.
        """
        if self.side_history and stamp_ns <= self.side_history[-1][0]:
            return
        if self.side_history and stamp_ns - self.side_history[-1][0] > 250_000_000:
            self.side_history.clear()
        self.entry_x = None
        c, s = math.cos(ego.yaw), math.sin(ego.yaw)
        x = ego.x + points[:, 0] * c - points[:, 1] * s
        y = ego.y + points[:, 0] * s + points[:, 1] * c
        lane_y = np.interp(x, path[:, 0], path[:, 1])
        lateral = y - lane_y
        valid = (
            (heights > 0.3)
            & (heights < 2.1)
            & (x > ego.x + 1.8)
            & (x < min(ego.x + 30.0, path[-1, 0]))
            & (abs(lateral) > 1.1)
            & (abs(lateral) < 4.5)
        )
        clusters = []
        for side in (-1, 1):
            ids = np.flatnonzero(valid & (side * lateral > 0))
            if len(ids) < 3:
                continue
            ids = ids[np.argsort(x[ids])]
            for region in np.split(ids, np.flatnonzero(np.diff(x[ids]) > 0.45) + 1):
                if len(region) < 3 or x[region[-1]] - x[region[0]] > 1.8:
                    continue
                d = side * lateral[region]
                edge = float(np.partition(d, 2)[2])
                clusters.append((side, float(x[region[0]]), edge))
        self.side_history.append((stamp_ns, clusters))
        if ego.speed < 0.1:
            return
        for side, x0, y0 in clusters:
            gap = x0 - ego.x
            for ts, previous in self.side_history:
                dt = (stamp_ns - ts) * 1e-9
                if not 0.15 <= dt <= 0.35:
                    continue
                for old_side, x1, y1 in previous:
                    if side != old_side or abs(x1 - x0) > 0.5:
                        continue
                    approach = (y1 - y0) / dt
                    if 0.55 <= approach <= 6.5 and (y0 - 1.1) / approach <= min(
                        2.0, gap / ego.speed + 0.2
                    ):
                        self.entry_x = x0 if self.entry_x is None else min(x0, self.entry_x)

    def observe(self, stamp_ns, obstacle_x):
        # Count fresh laser frames, never count the same sample six times.
        if stamp_ns <= self.last_ns:
            return
        if stamp_ns - self.last_ns > 250_000_000:
            self.hits.clear()
            self.empty = 0
            self.rest_ns = None
            self.leader_speed = 0.0
        self.last_ns = stamp_ns
        if obstacle_x is None:
            self.empty += 1
            if self.empty >= 2:
                self.hits.clear()
                self.leader_speed = 0.0
            return
        self.empty = 0
        now = stamp_ns * 1e-9
        if self.hits and abs(obstacle_x - self.hits[-1][1]) > 1.8:
            self.hits.clear()
            self.leader_speed = 0.0
        self.hits.append((now, obstacle_x))
        if len(self.hits) >= 4:
            # A robust slope in world space separates an opening gap from a stopped obstacle.
            sample = list(self.hits)
            slopes = [
                (x - x0) / (t - t0)
                for i, (t, x) in enumerate(sample)
                for t0, x0 in sample[:i]
                if t - t0 > 0.15
            ]
            self.leader_speed = float(np.clip(np.median(slopes), 0.0, 13.0)) if slopes else 0.0

    def plan(self, ego, near, cruise):
        v = ego.speed
        lead = self.leader_speed if self.leader_speed > 1.0 else 0.0
        # Brake for a projected lane entry if the remaining distance is
        # within a vehicle half-length, actuator delay and braking distance.
        entering = (
            self.entry_x is not None and 0.0 < self.entry_x - ego.x < 2.65 + 0.35 * v + v * v / 12.0
        )
        if entering:
            self.holding = True
            self.empty = 0
        # Clearance must hold at cruise speed. Using the reduced braking
        # distance at rest would let us restart into the same barrier.
        clear = self.confirmed_clear(
            self.last_ns,
            not entering and (near is None or near > _stopping_distance(max(v, cruise))),
        )
        if self.holding:
            # Never release while rolling. Allow numerical noise in the multibody
            # speed estimate and require at least two fresh 10 Hz intervals.
            if v <= 0.005:
                if self.rest_ns is None:
                    self.rest_ns = self.last_ns
                self.stopped = self.last_ns - self.rest_ns >= 200_000_000
            else:
                self.rest_ns = None
                self.stopped = False
            moving_away = near is not None and near > 8 and lead > 1.0
            if self.stopped and not entering and (clear or moving_away):
                self.holding = self.stopped = False
                self.rest_ns = None
                self.resumes += 1
            else:
                return 0.0, "yielding"
        if near is None:
            return cruise, "follow lane"
        if near < _stopping_distance(v, lead):
            self.holding = True
            return 0.0, "yielding"
        if lead > 0:
            target = min(cruise, max(0.0, lead + 0.65 * (near - 6.8 - 1.5 * v)))
            if target < cruise:
                return target, "following"
        return cruise, "follow lane"
