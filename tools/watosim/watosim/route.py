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
"""Polyline geometry and a narrow reader for the WATO projected Ring Road map."""

from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from .types import Pose

RING_ROAD = Path(__file__).parent / "data" / "ringroad_utm.osm"


def lanelets(source: Path = RING_ROAD) -> np.ndarray:
    """Only the ordered forward ring. This file stores easting in lat, northing in lon."""
    root = ET.parse(source).getroot()
    nodes = {
        v.attrib["id"]: (float(v.attrib["lat"]), float(v.attrib["lon"]))
        for v in root.findall("node")
    }
    ways = {
        w.attrib["id"]: np.array([nodes[n.attrib["ref"]] for n in w.findall("nd")])
        for w in root.findall("way")
    }
    pieces = {}
    for r in root.findall("relation"):
        tags = {t.get("k"): t.get("v") for t in r.findall("tag")}
        match = re.fullmatch(r"ringroad_seg(\d+)_fwd", tags.get("name", ""))
        if not match:
            continue
        refs = {m.get("role"): m.get("ref") for m in r.findall("member")}
        left, right = ways[refs["left"]], ways[refs["right"]]
        if left.shape != right.shape or np.max(np.linalg.norm(left - right, axis=1)) > 8:
            raise ValueError("Expecting aligned projected WATO lane boundaries")
        pieces[int(match[1])] = (left + right) / 2
    if not pieces or set(pieces) != set(range(len(pieces))):
        raise ValueError("No contiguous WATO forward lanelets")
    for i, seg in pieces.items():
        nxt = pieces[(i + 1) % len(pieces)]
        if np.linalg.norm(seg[-1] - nxt[0]) > 0.1:
            raise ValueError(f"Discontinuity after lanelet {i}")
    return np.vstack([pieces[i][:-1] for i in range(len(pieces))] + [pieces[0][:1]])


class Route:
    def __init__(self, points, loop=False):
        self.loop = bool(loop)
        self.xy = np.asarray(points, dtype=float)
        if (
            self.xy.ndim != 2
            or self.xy.shape[1] != 2
            or len(self.xy) < 2
            or not np.all(np.isfinite(self.xy))
        ):
            raise ValueError("Route must be a finite list of at least two XY pairs")
        delta = np.diff(self.xy, axis=0)
        self.lengths = np.linalg.norm(delta, axis=1)
        if np.min(self.lengths) < 1e-6:
            raise ValueError("Zero length segment")
        self.unit = delta / self.lengths[:, None]
        self.s = np.r_[0.0, np.cumsum(self.lengths)]
        self.length = float(self.s[-1])
        self.points = tuple((float(x), float(y)) for x, y in self.xy)

    def sample(self, s):
        s = np.asarray(s, dtype=float)
        if self.loop:
            s = s % self.length
        return np.stack([np.interp(s, self.s, arr) for arr in self.xy.T], axis=-1)

    def pose(self, s, lateral=0.0, speed=0.0):
        x, y = self.sample(s)
        dx, dy = self.sample(s + 0.25) - self.sample(s - 0.25)
        a = math.atan2(dy, dx)
        return Pose(float(x) - math.sin(a) * lateral, float(y) + math.cos(a) * lateral, a, speed)

    def project(self, x, y):
        offset = np.array([x, y]) - self.xy[:-1]
        dots = np.sum(offset * self.unit, axis=1).clip(0, self.lengths)
        error = offset - dots[:, None] * self.unit
        idx = int(np.argmin(np.sum(error**2, axis=1)))
        dx, dy = error[idx]
        ux, uy = self.unit[idx]
        return float(self.s[idx] + dots[idx]), float(ux * dy - uy * dx)

    def difference(self, a, b):
        d = a - b
        if self.loop:
            return (d + self.length / 2) % self.length - self.length / 2
        return d
