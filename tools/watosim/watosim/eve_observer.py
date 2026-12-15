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
"""Measured scan registration, foreground extraction and calibrated lamp classification.

No actor geometry, traffic phase, ego state or pose labels enter this module.
The map comprises occupied voxels, a height field and optional signal landmarks.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from .drive_ros import intrinsics
from .reality_view import chase_pose
from .types import Pose


def world(points, p, z):
    c, s = math.cos(p.yaw), math.sin(p.yaw)
    q = np.asarray(points, dtype=np.float64)
    return np.column_stack(
        [p.x + c * q[:, 0] - s * q[:, 1], p.y + s * q[:, 0] + c * q[:, 1], q[:, 2] + z]
    )


@dataclass(frozen=True)
class Registration:
    pose: Pose
    matches: int
    residual: float
    accepted: bool


class ScanMap:
    def __init__(self, centres, edge, height):
        self.map = cKDTree(np.asarray(centres, dtype=np.float64))
        self.height = height
        self.edge = float(edge)

    def register(self, prior, raw):
        # Elevated static roadside points only. Work in the simulated base frame.
        pts = np.asarray(raw)[:, :3]
        pts = pts[
            np.isfinite(pts).all(1)
            & (pts[:, 2] > 0.55)
            & (pts[:, 2] < 4.8)
            & (np.abs(pts[:, 1]) > 3.0)
        ]
        pts = pts[:: max(1, len(pts) // 1000)]

        def reject():
            return Registration(prior, 0, 0.0, False)

        if len(pts) < 70:
            return reject()
        p = prior
        for i in range(8):
            z = float(self.height(p.x, p.y))
            if not math.isfinite(z):
                return reject()
            xyz = world(pts, p, z)
            dist, ids = self.map.query(xyz, distance_upper_bound=0.7 if i < 3 else 0.38)
            good = np.isfinite(dist)
            if good.sum() < 70 or good.mean() < 0.28:
                return reject()
            a = xyz[good, :2]
            centres = self.map.data[ids[good], :2]
            delta = centres - a
            # Each cell is a box. Large residuals are Huber downweighted.
            w = np.minimum(1.0, 0.16 / np.maximum(dist[good], 1.0e-6))
            dxy = a - np.array((p.x, p.y))
            j = np.column_stack((-dxy[:, 1], dxy[:, 0]))
            javg = np.average(j, 0, weights=w)
            denom = (w * ((j - javg) ** 2).sum(1)).sum()
            if denom < len(a) * 3:
                return reject()
            yaw = np.clip((w * ((j - javg) * delta).sum(1)).sum() / denom, -0.008, 0.008)
            step = np.average(delta - j * yaw, 0, weights=w).clip(-0.12, 0.12)
            p = Pose(float(p.x + step[0]), float(p.y + step[1]), float(p.yaw + yaw), prior.speed)
            if math.hypot(p.x - prior.x, p.y - prior.y) > 0.7 or abs(p.yaw - prior.yaw) > 0.035:
                return reject()
            if np.linalg.norm(step) < 0.001 and abs(yaw) < 0.0001:
                break
        residual = float(np.median(dist[good]))
        if residual > self.edge * 1.15:
            return reject()
        return Registration(p, int(good.sum()), residual, True)

    def boxes(self, p, returns, heights):
        """Cluster elevated Patchwork++ points that disagree with the static voxel map."""
        pts = np.asarray(returns)[:, :3]
        valid = (
            (heights > 0.28)
            & (heights < 2.6)
            & np.isfinite(pts).all(1)
            & (pts[:, 0] > -10)
            & (pts[:, 0] < 38)
            & (abs(pts[:, 1]) < 10)
        )
        xyz = world(pts[valid], p, self.height(p.x, p.y))
        d, _ = self.map.query(xyz, distance_upper_bound=0.40)
        xyz = xyz[np.isinf(d)]
        if len(xyz) < 5:
            return []
        # One return per 12 cm voxel keeps the radius graph bounded.
        xyz = xyz[np.unique(np.floor(xyz / 0.12), axis=0, return_index=True)[1]]
        if len(xyz) < 4:
            return []
        edges = cKDTree(xyz[:, :2]).query_pairs(0.65, output_type="ndarray")
        graph = coo_matrix((np.ones(len(edges)), edges.T), shape=(len(xyz), len(xyz)))
        n, labels = connected_components(graph, directed=False)
        boxes = []
        for label in range(n):
            a = xyz[labels == label]
            if len(a) < 4:
                continue
            lo, hi = np.quantile(a, [0.01, 0.99], axis=0)
            size = hi - lo
            if size[2] < 0.38 or max(size[:2]) > 13:
                continue
            centre = (lo + hi) * 0.5
            width = max(size[:2])
            kind = "vehicle" if width > 1.45 else "pedestrian"
            boxes.append((centre, np.maximum(size, [0.48, 0.48, 0.65]), kind))
        return boxes


def lamp(image, pose, z, fixture):
    """Classify chroma in the projected lens discs. Unknown is a separate result."""
    if image is None or fixture is None:
        return "unknown"
    h, w = image.shape[:2]
    optical = chase_pose([pose.x, pose.y, z], pose.yaw, 0.0, -0.241, 1.977)
    k = intrinsics(w, h)
    evidence = []
    for phase, height in zip(("red", "yellow", "green"), (3.68, 3.23, 2.78), strict=True):
        a = fixture["yaw"]
        centre = np.array(
            [
                fixture["x"] + 0.35 * math.cos(a),
                fixture["y"] + 0.35 * math.sin(a),
                fixture["z"] + height,
            ]
        )
        v = (centre - optical[:3, 3]) @ optical[:3, :3]
        if v[2] < 1:
            continue
        u, vv = (k @ v)[:2] / v[2]
        r = max(2, int(math.ceil(0.20 * k[0, 0] / v[2])))
        x, y = round(u), round(vv)
        if not 0 <= x < w or not 0 <= y < h:
            continue
        a = image[max(0, y - r) : y + r + 1, max(0, x - r) : x + r + 1, :3].astype(np.int16)
        red, g, b = a.transpose(2, 0, 1)
        score = {
            "red": (red > 145) & (red > g * 1.8) & (red > b * 1.8),
            "green": (g > 115) & (g > red * 1.5) & (g > b * 1.15),
            "yellow": (red > 160) & (g > 96) & (g > 0.51 * red) & (g < 0.86 * red) & (b < 65),
        }[phase]
        if score.sum() >= max(2, 0.07 * score.size):
            evidence.append((score.mean(), phase))
    return max(evidence)[1] if evidence else "unknown"
