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
"""Deterministic LiDAR front end for the CPU prototype. No scene objects are inputs."""

from dataclasses import dataclass
from math import hypot

import numpy as np

from .sensing import rotation, world_points
from .types import Pose, Scan, Track


def clusters(points):
    # Occupied XY cells connect across neighbouring scan columns. One result per
    # visible surface, deliberately without ground-truth shape or identity.
    cells = {}
    for i, xy in enumerate(np.floor(points / 1.1).astype(int)):
        cells.setdefault(tuple(xy), []).append(i)
    while cells:
        queue = [next(iter(cells))]
        indices = []
        while queue:
            i, j = queue.pop()
            if (i, j) not in cells:
                continue
            indices.extend(cells.pop((i, j)))
            queue.extend(
                (i + a, j + b) for a in (-1, 0, 1) for b in (-1, 0, 1) if (i + a, j + b) in cells
            )
        if len(indices) >= 3:
            yield points[indices]


@dataclass
class _Object:
    state: Track
    points: np.ndarray
    time: float

    def predict(self, t):
        dt = t - self.time
        a = self.state
        return Track(a.id, a.x + dt * a.vx, a.y + dt * a.vy, a.vx, a.vy, a.radius)


class LocalWorld:
    """Short-lived surface tracks and queryable constant-velocity occupancy."""

    def __init__(self):
        self.objects = []
        self.next_id = 1
        self.last = None
        self.sensor_pose = None
        self.horizon = None

    def observe(self, scan: Scan, capture_pose: Pose):
        now = scan.time_ns * 1e-9
        if self.last is not None and now <= self.last:
            raise ValueError("Out-of-order scan")
        self.last = now
        self.sensor_pose = capture_pose
        points = world_points(scan, capture_pose)
        # Angular visibility buffer preserves free space vs space hidden by objects.
        rel = points - [capture_pose.x, capture_pose.y]
        az = self._azimuth(rel)
        self.horizon = np.full(720, 60.0)
        np.minimum.at(self.horizon, az, np.linalg.norm(rel, axis=1))
        self.horizon = np.minimum.reduce([np.roll(self.horizon, i) for i in (-1, 0, 1)])
        unused = {o.state.id: o for o in self.objects if now - o.time <= 0.27}
        updated = []
        for cloud in clusters(points):
            lower, upper = cloud.min(axis=0), cloud.max(axis=0)
            x, y = map(float, (lower + upper) * 0.5)
            radius = float(np.linalg.norm(upper - lower) * 0.5)
            match = 1.9
            found = None
            for obj in unused.values():
                pred = obj.predict(now)
                d = hypot(x - pred.x, y - pred.y)
                if d < match:
                    found = obj
                    match = d
            vx = vy = 0.0
            if found is not None:
                old = found.state
                ident = old.id
                del unused[ident]
                elapsed = now - found.time

                # A newly exposed side of a vehicle moves its centroid abruptly.
                # Clip those outliers before smoothing the observed velocity.
                def fuse(coord, prior, v, elapsed=elapsed):
                    speed = (coord - prior) / elapsed
                    return 0.60 * v + 0.40 * max(-12.0, min(12.0, speed))

                vx = fuse(x, old.x, old.vx)
                vy = fuse(y, old.y, old.vy)
                # Partial side views of a rigid obstacle can change surface area
                # without a real change in velocity. Look for stable returns.
                if (
                    elapsed > 0.1
                    or min(radius, old.radius) < 0.075
                    or abs(radius - old.radius) > 0.4
                ):
                    vx = vy = 0.0
                elif radius > 1.0 or old.radius > 1.0:
                    sample = cloud[:: max(1, len(cloud) // 50)]
                    prev = found.points[:: max(1, len(found.points) // 100)]
                    dist = np.sum((sample[:, None] - prev[None, :]) ** 2, axis=-1)
                    if np.mean(dist.min(axis=1) < 0.095**2) > 0.22:
                        vx = vy = 0.0
            else:
                ident = self.next_id
                self.next_id += 1
            updated.append(_Object(Track(ident, x, y, vx, vy, radius), cloud, now))
        self.objects = updated + list(unused.values())

    @staticmethod
    def _azimuth(rel):
        return np.rint(np.arctan2(rel[:, 1], rel[:, 0]) * 360 / np.pi).astype(int) % 720

    def occluded(self, points):
        """Which map XY probes are behind the nearest measured surface?"""
        if self.last is None:
            return np.ones(len(points), dtype=bool)
        rays = np.asarray(points) - [self.sensor_pose.x, self.sensor_pose.y]
        return np.linalg.norm(rays, axis=1) > self.horizon[self._azimuth(rays)] + 0.25

    def tracks(self, t):
        return tuple(o.predict(t) for o in self.objects if t - o.time <= 0.32)

    def points(self, t):
        clouds = [
            o.points + np.array((o.state.vx, o.state.vy)) * (t - o.time)
            for o in self.objects
            if -0.001 <= t - o.time <= 3.5
        ]
        if not clouds:
            return np.empty((0, 2))
        return np.concatenate(clouds)

    def occupancy(self, ego: Pose, t: float, *, future=0.0, width=160, resolution=0.25):
        """Ego-centred grid[y,x]. -1 unknown, 0 ray clear now, 100 predicted surface."""
        grid = np.full((width, width), -1, np.int8)
        if self.last is None or t - self.last > 0.32:
            return grid
        R = rotation(ego.yaw)
        if future == 0:
            y, x = np.indices(grid.shape)
            local = (np.stack((x.ravel(), y.ravel()), axis=-1) + 0.5 - width / 2) * resolution
            rays = local @ R.T + [ego.x - self.sensor_pose.x, ego.y - self.sensor_pose.y]
            visible = np.linalg.norm(rays, axis=1) < self.horizon[self._azimuth(rays)]
            grid.flat[visible] = 0
        xy = (self.points(t + future) - [ego.x, ego.y]) @ R
        ij = np.floor(xy / resolution + width / 2).astype(int)
        ij = ij[np.all((ij >= 0) & (ij < width), axis=1)]
        grid[ij[:, 1], ij[:, 0]] = 100
        return grid
