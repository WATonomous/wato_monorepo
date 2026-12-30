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
"""Simulated bumper radar. One noisy first return per horizontal azimuth cell."""

import math
from collections.abc import Iterable

import numpy as np

from .types import Body, Pose

MOUNT_X = 1.9
HEIGHT = 0.6
MIN_RANGE = 0.3
MAX_RANGE = 80.0
HALF_FOV = math.radians(60)
BEAMS = np.deg2rad(np.arange(-60, 61, dtype=float))
SUBRAYS = np.clip(BEAMS[:, None] + np.deg2rad(np.linspace(-0.4, 0.4, 5)), -HALF_FOV, HALF_FOV)
DX, DY = np.cos(SUBRAYS), np.sin(SUBRAYS)


def _entry(x, y, c, s, length, width):
    """Slab intersections in the horizontal slice through an oriented box."""
    near = np.zeros_like(DX)
    far = np.full_like(DX, MAX_RANGE)
    for center, direction, half in (
        (x * c + y * s, DX * c + DY * s, length / 2),
        (y * c - x * s, DY * c - DX * s, width / 2),
    ):
        parallel = np.abs(direction) < 1e-12
        den = np.where(parallel, 1.0, direction)
        a, b = (center - half) / den, (center + half) / den
        np.maximum(near, np.minimum(a, b), out=near, where=~parallel)
        np.minimum(far, np.maximum(a, b), out=far, where=~parallel)
        if abs(center) > half:
            far[parallel] = -1
    return np.where(near <= far, near, np.inf)


class Radar:
    """Forward range and Doppler samples in base_footprint, positive speed receding."""

    def __init__(self, seed: int):
        self.seed = seed

    def capture(self, ego: Pose, bodies: Iterable[Body], time_ns: int) -> np.ndarray:
        """Return float32 columns x forward, y left, z above road and radial speed."""
        ce, se = math.cos(ego.yaw), math.sin(ego.yaw)
        ranges = np.full_like(DX, np.inf)
        speeds = np.zeros_like(DX)
        for body in bodies:
            if body.height < HEIGHT:
                continue
            p = body.pose
            east, north = p.x - ego.x, p.y - ego.y
            x = east * ce + north * se - MOUNT_X
            y = north * ce - east * se
            radius = math.hypot(body.length, body.width) / 2
            if x < -radius or math.hypot(x, y) > MAX_RANGE + radius:
                continue
            c, s = math.cos(p.yaw - ego.yaw), math.sin(p.yaw - ego.yaw)
            distance = _entry(x, y, c, s, body.length, body.width)
            radial = (p.speed * c - ego.speed) * DX + (p.speed * s) * DY
            # Break exact ties deterministically without using actor ID or class.
            tie = (distance == ranges) & np.isfinite(distance) & (radial < speeds)
            hit = (distance < ranges) | tie
            ranges[hit] = distance[hit]
            speeds[hit] = radial[hit]

        # A near obstacle can mask the whole cell even inside the blind range.
        beam = np.arange(len(BEAMS))
        ray = np.argmin(ranges, axis=1)
        first = ranges[beam, ray]
        valid = (first >= MIN_RANGE) & (first <= MAX_RANGE)
        if not valid.any():
            return np.empty((0, 4), dtype=np.float32)

        # Draw for every cell so occlusion elsewhere cannot shift a beam's noise.
        rng = np.random.default_rng([self.seed, time_ns, 0x524144])
        dr, da, dv = rng.standard_normal((3, len(BEAMS)))
        r = np.clip(first[valid] + 0.05 * dr[valid], MIN_RANGE, MAX_RANGE)
        angle = BEAMS + np.deg2rad(np.clip(0.12 * da, -0.49, 0.49))
        angle = np.clip(angle[valid], -HALF_FOV, HALF_FOV)
        points = np.empty((len(r), 4), dtype=np.float32)
        points[:, 0] = MOUNT_X + r * np.cos(angle)
        points[:, 1] = r * np.sin(angle)
        points[:, 2] = HEIGHT
        points[:, 3] = speeds[beam, ray][valid] + 0.1 * dv[valid]
        return points
