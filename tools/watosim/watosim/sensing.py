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
"""Occlusion-aware roof LiDAR. Raw point returns carry no actor labels."""

import ctypes as ct
import math
from pathlib import Path

import numpy as np

from .types import Pose, Scan

HEIGHT = 1.9
MAX_RANGE = 65.0


def rotation(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def world_points(scan: Scan, pose: Pose):
    pts = scan.points
    return pts[pts[:, 2] > 0.18 - HEIGHT, :2] @ rotation(pose.yaw).T + [pose.x, pose.y]


def numpy_ranges(dirs, boxes):
    """Ray/slab intersection. Rotate rays into the oriented box frame."""
    result = np.full(len(dirs), MAX_RANGE)
    np.divide(-HEIGHT, dirs[:, 2], out=result, where=dirs[:, 2] < -1e-12)
    np.minimum(result, MAX_RANGE, out=result)
    dx, dy, dz = dirs.T
    for x, y, c, s, hl, hw, h in boxes:
        near = np.zeros_like(result)
        far = result.copy()
        for o, dirn, r in (
            (-x * c - y * s, dx * c + dy * s, hl),
            (x * s - y * c, -dx * s + dy * c, hw),
            (HEIGHT - h * 0.5, dz, h * 0.5),
        ):
            parallel = np.abs(dirn) < 1e-12
            den = np.where(parallel, 1.0, dirn)
            a, b = (-r - o) / den, (r - o) / den
            np.maximum(near, np.minimum(a, b), out=near, where=~parallel)
            np.minimum(far, np.maximum(a, b), out=far, where=~parallel)
            if abs(o) > r:
                far[parallel] = -1.0
        np.copyto(result, near, where=near <= far)
    return result


def native_ranges(library):
    fn = ct.CDLL(str(Path(library).resolve())).wato_ranges
    ptr = np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")
    fn.argtypes = [ptr, ct.c_size_t, ptr, ct.c_size_t, ct.c_double, ct.c_double, ptr]
    fn.restype = None

    def query(dirs, boxes):
        if dirs.shape != (len(dirs), 3) or boxes.shape != (len(boxes), 7):
            raise ValueError("Bad ray/box shape")
        result = np.empty(len(dirs))
        fn(dirs, len(dirs), boxes, len(boxes), HEIGHT, MAX_RANGE, result)
        return result

    return query


class Lidar:
    def __init__(self, seed: int, library=None, noise=0.008):
        self.rng = np.random.default_rng(seed)
        self.noise = noise
        a, h = np.meshgrid(
            np.arange(720) * math.pi / 360,
            np.deg2rad([-24, -18, -12, -9, -7, -6, -5, -4, -3, -2, -1.5, -1, -0.6, 0, 1, 3]),
        )
        self.rays = np.stack(
            (np.cos(a) * np.cos(h), np.sin(a) * np.cos(h), np.sin(h)), axis=-1
        ).reshape(-1, 3)
        self.query = native_ranges(library) if library else numpy_ranges

    def capture(self, ego: Pose, bodies, time_ns):
        boxes = []
        R = rotation(ego.yaw)
        for b in bodies:
            x, y = np.array([b.pose.x - ego.x, b.pose.y - ego.y]) @ R
            if math.hypot(x, y) > MAX_RANGE + b.length:
                continue
            dyaw = b.pose.yaw - ego.yaw
            boxes.append(
                (x, y, math.cos(dyaw), math.sin(dyaw), b.length / 2, b.width / 2, b.height)
            )
        lengths = self.query(self.rays, np.array(boxes, dtype=float).reshape(-1, 7))
        valid = (lengths < MAX_RANGE) & (lengths > 0.1)
        dist = lengths[valid]
        points = np.empty((len(dist), 4), dtype=np.float32)
        points[:, :3] = (
            self.rays[valid] * (dist + self.rng.normal(0, self.noise, len(dist)))[:, None]
        )
        points[:, 3] = 1 / (1 + dist * 0.04)
        return Scan(time_ns, points)
