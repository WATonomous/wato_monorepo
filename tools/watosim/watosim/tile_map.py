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
"""Register an EVE capture to its NovAtel fixes and the WATO Ring Road Lanelet2 map.

All spatial work at runtime is in metres. The published GPS coordinates are
estimates for simulation. Never substitute the local lane correction for a
surveyed global transform.
"""

from __future__ import annotations

import argparse
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from .route import RING_ROAD


def _rotation(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])


def _geodetic_basis(e, n):
    x, y = np.broadcast_arrays(np.asarray(e) / 200.0, np.asarray(n) / 200.0)
    return np.stack(
        [np.ones_like(x), x, y, x * x, x * y, y * y, x * x * x, x * x * y, x * y * y, y * y * y],
        axis=-1,
    )


def _as_scalar(v):
    return float(v) if np.ndim(v) == 0 else v


class TileMap:
    """Local XY to UTM 17N, WGS84 and a paint-corrected right-hand lane."""

    def __init__(self, tile):
        with np.load(Path(tile) / "map.npz", allow_pickle=False) as data:
            if data["version"].item() != 1 or data["epsg"].item() != 32617:
                raise ValueError("Expected Ring Road map version 1 in UTM 17N")
            self.origin = data["origin"]
            self.yaw_to_utm = float(data["yaw"])
            self._coeff = data["geodetic"]
            self.route = data["route"]
            self.stripe = data["stripe"]
            self.width = float(data["width"])
            self.segments = data["segments"]
        if (
            self.origin.shape != (3,)
            or self._coeff.shape != (10, 2)
            or self.route.ndim != 2
            or self.route.shape[1] != 2
            or len(self.route) < 2
            or self.route.shape != self.stripe.shape
            or self.width <= 0
            or not np.all(np.diff(self.route[:, 0]) > 0)
            or not all(
                np.all(np.isfinite(x))
                for x in (
                    self._coeff,
                    self.origin,
                    self.route,
                    self.stripe,
                    self.yaw_to_utm,
                    self.width,
                )
            )
        ):
            raise ValueError("Invalid tile map geometry")
        self._rot = _rotation(self.yaw_to_utm)

    def to_utm(self, x, y):
        """Easting and northing in metres. Accepts scalars and broadcastable arrays."""
        p = np.stack(np.broadcast_arrays(x, y), -1) @ self._rot.T + self.origin[:2]
        return _as_scalar(p[..., 0]), _as_scalar(p[..., 1])

    def from_utm(self, easting, northing):
        p = (np.stack(np.broadcast_arrays(easting, northing), -1) - self.origin[:2]) @ self._rot
        return _as_scalar(p[..., 0]), _as_scalar(p[..., 1])

    def gps(self, x, y, z):
        """WGS84 latitude, longitude in degrees, ellipsoid height in metres.

        The argument is the local point to report. Callers apply any lever arm.
        """
        x, y, z = np.broadcast_arrays(x, y, z)
        local = np.stack([x, y], -1) @ self._rot.T
        if not np.isfinite(local).all() or not np.isfinite(z).all() or np.max(np.abs(local)) > 225:
            raise ValueError("GPS request outside the local conversion domain")
        angular = _geodetic_basis(local[..., 0], local[..., 1]) @ self._coeff
        return (
            _as_scalar(angular[..., 0]),
            _as_scalar(angular[..., 1]),
            _as_scalar(z + self.origin[2]),
        )


def _axis(source):
    """WATO generator's shared road axis is the _fwd RIGHT way."""
    osm = ET.parse(source).getroot()
    nodes = {n.get("id"): (float(n.get("lat")), float(n.get("lon"))) for n in osm.findall("node")}
    ways = {
        w.get("id"): np.array([nodes[v.get("ref")] for v in w.findall("nd")])
        for w in osm.findall("way")
    }
    segs = {}
    for rel in osm.findall("relation"):
        t = {a.get("k"): a.get("v") for a in rel.findall("tag")}
        m = re.fullmatch(r"ringroad_seg(\d+)_fwd", t.get("name", ""))
        if m:
            refs = {a.get("role"): a.get("ref") for a in rel.findall("member")}
            axis = ways[refs["right"]]
            width = np.linalg.norm(ways[refs["left"]] - axis, axis=1)
            segs[int(m[1])] = (axis, int(rel.get("id")), width)
    if not segs or set(segs) != set(range(len(segs))):
        raise ValueError("Requires ordered WATO forward lanelets")
    axis, ids, widths = zip(*(segs[i] for i in range(len(segs))), strict=True)
    return (
        np.vstack([a[:-1] for a in axis]),
        np.concatenate([np.full(len(a) - 1, i) for a, i in zip(axis, ids, strict=True)]),
        float(np.median(np.concatenate(widths))),
    )


def _fixes(source, start, duration):
    """Reconstruct device-relative INSPVA times despite buffered ROS arrival bursts."""
    from pyproj import Transformer

    from .log_scene import _mounts, _window
    from .sensor_log import stamp_ns

    topo = {"/lidar_cc/velodyne_points": "sensor_msgs/msg/PointCloud2"}
    first_scan = next(_window(source, topo, start, duration, 0), None)
    if first_scan is None:
        raise ValueError("No roof LiDAR scans in the requested window")
    first = first_scan[1]
    epoch = stamp_ns(first)
    antenna = _mounts(source, "base_footprint")["gps_imu_antenna"][:3, 3]
    topics = {"/novatel/oem7/inspva": "novatel_oem7_msgs/msg/INSPVA"}
    records = []
    for _, msg, _ in _window(source, topics, max(0.0, start - 8.0), duration + min(8.0, start), 0):
        if msg.status.status != 3:  # INSPVA INS_SOLUTION_GOOD only
            continue
        header = msg.nov_header
        gps_ms = header.gps_week_number * 604800000 + header.gps_week_milliseconds
        records.append(
            [(stamp_ns(msg) - epoch) * 1e-9, gps_ms, msg.longitude, msg.latitude, msg.height]
        )
    if len(records) < 20:
        raise ValueError("Too few NovAtel INSPVA observations")
    raw = np.array(records)
    seconds = (raw[:, 1] - raw[0, 1]) * 0.001
    # Match the clean early portion of the log, ignoring delayed delivery batches.
    lag = raw[:, 0] - seconds
    arrivals = seconds + np.median(lag[lag < np.percentile(lag, 10) + 0.01])
    trans = Transformer.from_crs(4326, 32617, always_xy=True)
    e, n = trans.transform(raw[:, 2], raw[:, 3])
    return arrivals, np.column_stack((e, n, raw[:, 4])), antenna, raw[:, 0]


def _register(times, path, tf, fixes, antenna):
    """Fit SE(2) on timestamped antenna positions, preserving metric scale."""
    use = (tf > times[0] + 0.2) & (tf < times[-1] - 0.2)
    ts = tf[use]
    obs = fixes[use]
    if len(ts) < 20 or np.ptp(ts) < 1.0 or np.any(np.diff(ts) <= 0):
        raise ValueError("Insufficient overlapping receiver-clock coverage")

    def sample(t):
        return np.stack([np.interp(t, times, d) for d in path.T], axis=1)

    tangent = (sample(ts + 0.12) - sample(ts - 0.12))[:, :2]
    tangent /= np.maximum(np.linalg.norm(tangent, axis=1, keepdims=True), 1e-6)
    pred = sample(ts)
    pred[:, :2] += antenna[0] * tangent + antenna[1] * np.column_stack(
        (-tangent[:, 1], tangent[:, 0])
    )
    pred[:, 2] += antenna[2]
    # Interleaved check samples are excluded from the pose fit.
    valid = np.arange(len(ts)) % 5 != 0
    src, dst = pred[valid, :2], obs[valid, :2]
    if np.linalg.norm(src[-1] - src[0]) < 8:
        raise ValueError("Insufficient GPS baseline")
    u, _, v = np.linalg.svd((dst - dst.mean(0)).T @ (src - src.mean(0)))
    rot = u @ np.diag([1, np.sign(np.linalg.det(u @ v))]) @ v
    origin = np.r_[dst.mean(0) - rot @ src.mean(0), np.median(obs[valid, 2] - pred[valid, 2])]
    delta = (pred[~valid, :2] @ rot.T + origin[:2]) - obs[~valid, :2]
    check = np.linalg.norm(delta, axis=1)
    return (
        rot,
        origin,
        {
            "count": len(ts),
            "span": ts[-1] - ts[0],
            "holdout": len(check),
            "xy_rms": np.sqrt(np.mean(check**2)),
            "xy_max": check.max(),
            "z_rms": np.sqrt(np.mean((pred[~valid, 2] + origin[2] - obs[~valid, 2]) ** 2)),
        },
    )


def _stripe(tile, path):
    import cv2

    image = cv2.imread(str(tile / "surface.jpg"))
    if image is None:
        raise ValueError("Missing surface.jpg")
    with np.load(tile / "surface.npz", allow_pickle=False) as atlas:
        ox, oy = atlas["origin"]
        scale = float(atlas["resolution"])
        confidence = atlas["confidence"]
    # Search for the yellow divider on the left of the recorded trajectory.
    # The trajectory only defines the search corridor.
    offsets = np.arange(0.8, 2.91, scale)
    samples = []
    for x in np.arange(np.ceil(path[0, 0]) + 6.0, path[-1, 0] - 0.4, 0.4):
        ys = np.interp(x, path[:, 0], path[:, 1]) + offsets
        u = int((x - ox) / scale)
        v = ((ys - oy) / scale).astype(int)
        if u < 7 or u + 7 > image.shape[1] or v.min() < 0 or v.max() >= image.shape[0]:
            continue
        b, g, r = np.median(image[v, u - 7 : u + 7], axis=1).T
        score = (r + g) * 0.5 - b
        score[confidence[v, u] < 128] = 0.0
        if np.mean(np.partition(score, -4)[-4:]) > 14:
            samples.append((x, ys[np.argmax(score)]))
    if len(samples) < 50:
        raise ValueError("Too few reliable divider observations")
    return np.array(samples)


def _lane(path, axis, ids, width, paint):
    from scipy.ndimage import gaussian_filter1d, median_filter

    low, high = path[0, 0], path[-1, 0]
    use = (
        (axis[:, 0] > low - 30)
        & (axis[:, 0] < high + 35)
        & (np.abs(axis[:, 1] - path[:, 1].mean()) < 40)
    )
    segment = axis[use]
    if (
        len(segment) < 5
        or np.any(np.diff(segment[:, 0]) <= 0)
        or segment[0, 0] > low
        or segment[-1, 0] < high
    ):
        raise ValueError("Check global registration and forward lane direction")
    # Residual correction in metres along Y. The geodetic frame is unchanged.
    grid = np.arange(np.floor(low) - 9, np.ceil(high) + 10, 0.25)
    prior = gaussian_filter1d(np.interp(grid, *segment.T), 2.0 / 0.25)
    x, y = paint.T
    delta = y - np.interp(x, grid, prior)
    holdout = (np.floor(x / 2) % 4) == 1
    keep = ~holdout
    keep[~holdout] = np.abs(y[~holdout] - median_filter(y[~holdout], size=5)) < 0.25
    if keep.sum() < 20 or holdout.sum() < 5:
        raise ValueError("Insufficient lane support")
    smooth = gaussian_filter1d(prior + np.interp(grid, x[keep], delta[keep]), 2.5 / 0.25)
    xy = np.linspace(low, high, int(np.ceil((high - low) / 0.25)) + 1)
    stripe = np.column_stack([xy, np.interp(xy, grid, smooth)])
    # Shift to the right-hand lane along the normal and resample at regular X.
    angle = np.arctan(np.gradient(smooth, grid))
    cy = np.interp(xy, grid + 0.5 * width * np.sin(angle), smooth - 0.5 * width * np.cos(angle))
    route = np.column_stack([xy, cy])
    err = np.abs(np.interp(x[holdout], grid, smooth) - y[holdout])
    report = {
        "compared": int(holdout.sum()),
        "fit": int(keep.sum()),
        "prior_median": np.median(abs(delta[holdout])),
        "median": np.median(err),
        "p90": np.percentile(err, 90),
        "max": np.max(err),
        "route_max": np.max(abs(np.interp(path[:, 0], xy, cy) - path[:, 1])),
    }
    return stripe, route, np.unique(ids[use]), report


def _latlon_coefficients(origin):
    """Local cubic expansion of the inverse UTM mapping for NumPy-only playback."""
    from pyproj import Transformer

    inv = Transformer.from_crs(32617, 4326, always_xy=True)
    grid = np.linspace(-250.0, 250.0, 9)
    e, n = np.meshgrid(grid, grid)
    lon, lat = inv.transform(e.ravel() + origin[0], n.ravel() + origin[1])
    return np.linalg.lstsq(
        _geodetic_basis(e.ravel(), n.ravel()), np.column_stack([lat, lon]), rcond=None
    )[0]


def build(source, tile, start=7.5, duration=15.0, map_path=RING_ROAD):
    tile = Path(tile)
    with np.load(tile / "path.npz", allow_pickle=False) as pathfile:
        t, p = pathfile["times"], pathfile["points"]
    tf, obs, lever, raw = _fixes(source, start, duration)
    rot, origin, fix_report = _register(t, p, tf, obs, lever)
    axis, ids, width = _axis(map_path)
    stripe, route, segments, lane_report = _lane(
        p, (axis - origin[:2]) @ rot, ids, width, _stripe(tile, p)
    )
    yaw = np.arctan2(rot[1, 0], rot[0, 0])
    np.savez_compressed(
        tile / "map.npz",
        version=1,
        epsg=32617,
        origin=origin,
        yaw=yaw,
        geodetic=_latlon_coefficients(origin),
        stripe=stripe,
        route=route,
        width=width,
        segments=segments,
    )
    return {
        "map": "UTM 17N",
        "width": width,
        "yaw_degrees": np.degrees(yaw),
        "receiver_max_header_gap": np.diff(raw).max(),
        "registration": fix_report,
        "divider": lane_report,
    }


if __name__ == "__main__":
    import json

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("source", type=Path)
    p.add_argument("tile", type=Path)
    p.add_argument("--start", type=float, default=7.5)
    p.add_argument("--duration", type=float, default=15.0)
    p.add_argument("--map-path", type=Path, default=RING_ROAD)
    print(json.dumps(build(**vars(p.parse_args())), indent=2))
