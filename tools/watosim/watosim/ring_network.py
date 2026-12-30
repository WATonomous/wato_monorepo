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
"""A closed, two-lane Ring Road mesh with per-sample evidence and ray access.

Station increases with the WATO forward relations. Offsets are positive left.
Geometry stays in the existing local EVE frame even on the far side of the ring.
"""

from __future__ import annotations

import argparse
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial import cKDTree

from .route import RING_ROAD, Route
from .tile_map import TileMap, _axis
from .types import Pose

MAP, FILL, SCAN, TILE = range(4)
EDGE = 0.24


def _split_spur(points):
    """A repeated junction brackets a short out-and-back in the bundled OSM."""
    seen = {}
    spur = np.empty((0, 2))
    keep = np.ones(len(points), bool)
    for i, p in enumerate(points):
        key = tuple(p)
        if key in seen:
            j = seen[key]
            piece = points[j : i + 1]
            length = np.linalg.norm(np.diff(piece, axis=0), axis=1).sum()
            span = np.linalg.norm(piece - piece[0], axis=1).max()
            if length > 170 or span < 0.48 * length or len(spur):
                raise ValueError("Unrecognized duplicate junction in road map")
            keep[j:i] = False
            spur = piece
        seen[key] = i
    return keep, spur


def _stops(frame, source):
    root = ET.parse(source).getroot()
    nodes = {n.get("id"): (float(n.get("lat")), float(n.get("lon"))) for n in root.findall("node")}
    ways = {
        w.get("id"): np.array([nodes[v.get("ref")] for v in w.findall("nd")])
        for w in root.findall("way")
    }
    stops = []
    for rel in root.findall("relation"):
        tags = {a.get("k"): a.get("v") for a in rel.findall("tag")}
        if tags.get("subtype") != "all_way_stop":
            continue
        for member in rel.findall("member"):
            if member.get("role") == "stop_line":
                xy = ways[member.get("ref")][[0, -1]]
                stops.append(np.column_stack(frame.from_utm(*xy.T)))
    return np.array(stops).reshape(-1, 2, 2)


def base_map(tile, source=RING_ROAD):
    """Build the road axis in the tile frame, blending surveyed-image corrections at seams."""
    frame = TileMap(tile)
    mapped, ids, width = _axis(source)
    local = np.column_stack(frame.from_utm(*mapped.T))
    keep, spur = _split_spur(local)
    axis = local[keep]
    ring = Route(np.vstack([axis, axis[0]]), loop=True)
    n = round(ring.length / 0.5)
    station = np.arange(n) * ring.length / n
    approx = gaussian_filter1d(ring.sample(station), 5, axis=0, mode="wrap")
    # Use the measured divider on the visual tile only, with a smooth 12 m taper.
    stripe = frame.stripe
    valid = (approx[:, 0] >= stripe[0, 0]) & (approx[:, 0] <= stripe[-1, 0])
    delta = np.interp(approx[:, 0], *stripe.T) - approx[:, 1]
    valid &= abs(delta) < 5
    if valid.sum() < 10:
        raise ValueError("Visual tile is not aligned to the projected ring")
    u = np.clip(np.minimum(approx[:, 0] - stripe[0, 0], stripe[-1, 0] - approx[:, 0]) / 12, 0, 1)
    approx[valid, 1] += (u * u * (3 - 2 * u) * delta)[valid]
    xy = gaussian_filter1d(approx, 1.5, axis=0, mode="wrap")
    tangent = np.roll(xy, -1, axis=0) - np.roll(xy, 1, axis=0)
    tangent /= np.linalg.norm(tangent, axis=1)[:, None]
    left = np.column_stack([-tangent[:, 1], tangent[:, 0]])
    lateral = np.linspace(-width, width, 17)
    return {
        "xy": xy,
        "left": left,
        "lateral": lateral,
        "relation": ids[keep][np.searchsorted(ring.s[1:], station, side="right")],
        "spur": spur,
        "stops": _stops(frame, source),
        "origin": frame.origin,
        "utm_rotation": frame._rot,
        "raw_length": np.array(Route(np.vstack([local, local[0]])).length),
        "axis_length": np.array(ring.length),
    }


class RingNetwork:
    """Runtime mesh. Captured and generated surfaces share the same smooth loop."""

    def __init__(self, data):
        for name in (
            "xy",
            "left",
            "lateral",
            "z",
            "evidence",
            "source",
            "relation",
            "origin",
            "utm_rotation",
            "stops",
            "spur",
            "obstacles",
            "obstacle_support",
        ):
            setattr(self, name, np.asarray(data[name]))
        self.unconfirmed = np.asarray(data.get("unconfirmed", np.empty((0, 3), np.float32)))
        self.unconfirmed_support = np.asarray(
            data.get("unconfirmed_support", np.empty(0, np.int32))
        )
        n = len(self.xy)
        if (
            n < 16
            or self.xy.shape != (n, 2)
            or self.left.shape != (n, 2)
            or self.z.shape != (n, len(self.lateral))
            or self.evidence.shape != self.z.shape
            or self.source.shape != self.z.shape
            or self.obstacles.shape != (len(self.obstacle_support), 3)
            or self.unconfirmed.shape != (len(self.unconfirmed_support), 3)
            or not np.isfinite(self.unconfirmed).all()
            or self.relation.shape != (n,)
            or not np.all(np.diff(self.lateral) > 0)
            or not all(
                np.isfinite(x).all()
                for x in (self.xy, self.left, self.z, self.lateral, self.obstacles)
            )
            or not np.isin(self.evidence, [MAP, FILL, SCAN, TILE]).all()
        ):
            raise ValueError("Invalid Ring Road mesh")
        self.route = Route(np.vstack([self.xy, self.xy[0]]), loop=True)
        self.tree = cKDTree(self.xy)
        self.width = float(self.lateral[-1])
        self.length = self.route.length

    @classmethod
    def load(cls, tile):
        with np.load(Path(tile) / "ring.npz", allow_pickle=False) as data:
            if int(data["version"]) != 1:
                raise ValueError("Unsupported ring version")
            return cls(data)

    def sample(self, s, lateral=None):
        """Interpolate XYZ for scalar or array station. Default to the right-hand lane."""
        d = -self.width / 2 if lateral is None else lateral
        s, d = np.broadcast_arrays(
            np.asarray(s, dtype=float) % self.length, np.asarray(d, dtype=float)
        )
        if (
            not np.isfinite(s).all()
            or not np.isfinite(d).all()
            or np.any(abs(d) > self.width + 1e-6)
        ):
            raise ValueError("Query outside the road")
        i = np.searchsorted(self.route.s[1:], s, side="right") % len(self.xy)
        j = (i + 1) % len(self.xy)
        u = (s - self.route.s[i]) / self.route.lengths[i]
        along = (1 - u)[..., None] * self.left[i] + u[..., None] * self.left[j]
        xy = self.route.sample(s) + along * d[..., None]
        b = np.clip(np.searchsorted(self.lateral, d) - 1, 0, len(self.lateral) - 2)
        v = (d - self.lateral[b]) / (self.lateral[b + 1] - self.lateral[b])
        low = (1 - u) * self.z[i, b] + u * self.z[j, b]
        high = (1 - u) * self.z[i, b + 1] + u * self.z[j, b + 1]
        return np.concatenate([xy, ((1 - v) * low + v * high)[..., None]], axis=-1)

    def pose(self, s, *, reverse=False, speed=0.0):
        """Return a standard simulator pose, measured along the shared divider."""
        off = self.width / 2 if reverse else -self.width / 2
        x, y, _ = self.sample(s, off)
        a, b = self.sample([s - 0.35, s + 0.35], off)
        u = a - b if reverse else b - a
        return Pose(float(x), float(y), float(np.arctan2(u[1], u[0])), float(speed))

    def project(self, xy):
        """Vectorized projection on both edges neighboring each nearest axis sample."""
        q = np.asarray(xy, dtype=float)
        _, i = self.tree.query(q)
        a = (i - 1) % len(self.xy)

        def candidate(idx):
            delta = q - self.xy[idx]
            u = self.route.unit[idx]
            ds = np.clip(np.sum(delta * u, axis=-1), 0, self.route.lengths[idx])
            err = delta - u * ds[..., None]
            return (
                self.route.s[idx] + ds,
                u[..., 0] * err[..., 1] - u[..., 1] * err[..., 0],
                np.sum(err**2, axis=-1),
            )

        s1, d1, r1 = candidate(a)
        s2, d2, r2 = candidate(i)
        return np.where(r1 < r2, s1, s2) % self.length, np.where(r1 < r2, d1, d2)

    def lane(self, reverse=False):
        points = self.sample(self.route.s[:-1], self.width / 2 if reverse else -self.width / 2)
        if reverse:
            points = points[::-1]
        return Route(np.vstack([points[:, :2], points[:1, :2]]), loop=True)

    def triangles(self, *, curbs=True):
        n = len(self.xy)
        d = self.lateral
        z = self.z
        if curbs:
            d = np.r_[d[0] - 1.65, d[0] - 0.04, d, d[-1] + 0.04, d[-1] + 1.65]
            z = np.pad(z, ((0, 0), (2, 2)), mode="edge")
            z[:, [0, 1, -2, -1]] += 0.14
        xy = self.xy[:, None, :] + self.left[:, None, :] * d[None, :, None]
        vertices = np.dstack([xy, z]).reshape(-1, 3).astype("f4")
        idx = np.arange(n * len(d), dtype=np.int32).reshape(n, -1)
        a = idx[:, :-1].ravel()
        b = np.roll(idx, -1, axis=0)[:, :-1].ravel()
        faces = np.column_stack([a, b, a + 1, b, b + 1, a + 1]).reshape(-1, 3)
        return vertices, faces

    def export_obj(self, path):
        xyz, f = self.triangles()
        with Path(path).open("x") as out:
            out.write("# WATO Ring Road, local metres, Z up. Refer to ring.npz for provenance.\n")
            np.savetxt(out, xyz, fmt="v %.5f %.5f %.5f")
            np.savetxt(out, f + 1, fmt="f %d %d %d")

    def map_json(self, stride=4):
        ids = np.arange(0, len(self.xy), stride)
        return {
            "length_m": self.length,
            "lane_width_m": self.width,
            "station": self.route.s[ids].tolist(),
            "divider": self.sample(self.route.s[ids], 0).round(3).tolist(),
            "evidence": self.evidence.max(axis=1)[ids].tolist(),
            "stop_lines": self.stops.tolist(),
            "branch": self.spur.tolist(),
            "legend": ["map", "interpolated", "roof LiDAR", "visual tile"],
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    ingest = sub.add_parser("ingest")
    ingest.add_argument("tile", type=Path)
    ingest.add_argument("mcap", type=Path)
    ingest.add_argument("--out", type=Path, required=True)
    ingest.add_argument("--images", type=Path)
    ingest.add_argument("--image-stride", type=int, default=1)
    build = sub.add_parser("build")
    build.add_argument("--cache", type=Path)
    build.add_argument("tile", type=Path)
    build.add_argument("--mcap", type=Path, action="append", default=[])
    build.add_argument("--out", type=Path, required=True)
    for name in ("inspect", "export", "lap"):
        p = sub.add_parser(name)
        p.add_argument("tile", type=Path)
        if name == "export":
            p.add_argument("output", type=Path)
        if name == "lap":
            p.add_argument("--reverse", action="store_true")
            p.add_argument(
                "--include-unconfirmed",
                action="store_true",
                help="Include ambiguous road volume from a single recording in rays and contacts",
            )
            p.add_argument("--scans", type=int, default=32)
    args = parser.parse_args()
    if args.command == "ingest":
        from .ring_build import ingest as extract

        *_, quality, metadata = extract(
            args.tile, args.mcap, args.out, args.images, args.image_stride
        )
        result = {**metadata, "geometry": quality}
    elif args.command == "build":
        from .ring_build import build_network

        result = build_network(args.tile, args.mcap, args.out, args.cache)
    else:
        ring = RingNetwork.load(args.tile)
        if args.command == "export":
            ring.export_obj(args.output)
            result = {"mesh": str(args.output)}
        elif args.command == "lap":
            from .ring_scan import lap

            result = lap(
                ring, args.reverse, args.scans, include_unconfirmed=args.include_unconfirmed
            )
        else:
            result = json.loads((args.tile / "ring.json").read_text())
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
