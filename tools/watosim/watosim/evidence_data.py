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
"""Extract disjoint measured windows. Fit and scoring are separate commands."""

from __future__ import annotations

import argparse
import json
from bisect import bisect_left
from io import BytesIO
from pathlib import Path

import numpy as np
from PIL import Image

from .branch_data import HORIZONS, align, cells, features
from .field_data import _controls, _label, _past, _source
from .types import Pose

# Seconds from the first scan in the original EVE Ring Road part 4. Reserve
# entire gaps left by v2.0. The [0,9) interval is excluded from roof evaluation
# and fitting. Corner sweeps are a separate, post-freeze sensor transfer check.
PART4 = "d8a3aa98a37d8fd4ef309bb2062b5437a1bd21e6f6546e9ce53f5c229f94d9d2"
ROLES = {
    "fit": {"train": (21.25, 39.0), "validation": (13.25, 17.75)},
    "score": {"gap_a": (9.0, 13.0), "gap_b": (18.0, 21.0)},
    "other": {"separate_recording": (0.0, 39.0)},
    "corners": {"lidar_ne": (0.0, 9.0), "lidar_nw": (0.0, 9.0)},
}
OFFSETS = (-0.4, -0.2, 0.0, *HORIZONS)
ORIGIN = Pose(0.0, 0.0, 0.0, 0.0)


def project_history(packets, moves):
    """Quantize sensor returns *after* projection into each hypothetical query."""
    if len(packets) != 3 or np.shape(moves)[-2:] != (3, 6):
        raise ValueError("Three observations and three query horizons required")
    anchor = packets[-1][1]
    observed = [align(p[2], p[1], anchor) for p in packets]
    result = np.zeros((*moves.shape[:-1], 12, 36, 72), "f")
    for key in np.ndindex(moves.shape[:-1]):
        future = Pose(*moves[key][:4])
        each = result[key]
        for i, points in enumerate(observed):
            _, indices = cells(align(points, ORIGIN, future))
            each[3 * i : 3 * i + 3][indices] = 1
            np.add.at(each[9:12], indices, 1.0)
        each[9:] = np.minimum(1.0, np.log1p(each[9:]) / np.log(17))
    return result


def _nearest(times, stamp):
    idx = bisect_left(times, stamp)
    candidate = min(times[max(0, idx - 1) : idx + 1], key=lambda t: abs(t - stamp))
    return candidate if abs(stamp - candidate) <= 26_000_000 else None


def validate(ns, bounds):
    lo, hi = bounds
    if (
        ns.ndim != 2
        or ns.shape[1] != 3
        or len(ns) < 5
        or not np.issubdtype(ns.dtype, np.integer)
        or np.any(np.diff(ns, axis=1) <= 0)
        or np.any(np.diff(ns[:, 1]) <= 0)
        or np.min(ns) < round(lo * 1e9)
        or np.max(ns) >= round(hi * 1e9)
    ):
        raise ValueError("Invalid or leaking observation and label interval")


def _corners(file):
    from .log_scene import _mounts, _window, _xyz
    from .sensor_log import stamp_ns

    mounts = _mounts(file, "base_footprint")
    source = {k: {} for k in ROLES["corners"]}
    topics = {f"/{k}/velodyne_points": "sensor_msgs/msg/PointCloud2" for k in source}
    for topic, msg, _ in _window(file, topics, 0, 9.2, 0):
        k = topic.split("/")[1]
        mount = mounts[msg.header.frame_id.strip("/")]
        pts = _xyz(msg) @ mount[:3, :3].T + mount[:3, 3]
        keep = (np.abs(pts[:, 0]) > 2.65) | (np.abs(pts[:, 1]) > 1.3)
        keep &= (
            (pts[:, 2] >= 0.18)
            & (pts[:, 2] < 2.58)
            & (np.abs(pts[:, 1]) < 25)
            & (np.abs(pts[:, 0]) < 48)
        )
        source[k][stamp_ns(msg)] = pts[keep].astype("f")
    return source


def extract(file, out, role, *, offset_s=0):
    if offset_s and role != "other":
        raise ValueError("Exploratory offsets cannot replace the original split")
    scans, images, poses, cal, meta = _source(file, offset_s=offset_s)
    if (meta["source_sha256"] == PART4) != (role != "other"):
        raise ValueError("Wrong source for requested partition")
    origin = meta.pop("origin_ns", min(scans))
    camera, odom = map(sorted, (images, poses))
    corners = _corners(file) if role == "corners" else None
    if corners is not None:
        meta["roof_scans_read_for_time_origin"] = meta.pop("raw_scans")
        meta["raw_corner_scans"] = {k: len(v) for k, v in corners.items()}
    out.mkdir(exist_ok=True, parents=True)
    splits = ROLES[role]
    meta.update(role=role, found={}, sweep_step_ms=50, horizons_s=HORIZONS)
    radar = np.empty((0, 4), "f")
    for key, bounds in splits.items():
        if corners is not None:
            scans = corners[key]
        times = sorted(scans)
        lo, hi = [origin + round(t * 1e9) for t in bounds]
        rows = []
        cache = {}
        for anchor in times:
            if not lo <= anchor < hi:
                continue
            selected = [_nearest(times, anchor + round(dt * 1e9)) for dt in OFFSETS]
            if None in selected or selected[0] < lo or selected[-1] >= hi:
                continue
            k = [_past(odom, t, 20_000_000) for t in selected]
            im = [_past(camera, t, 100_000_000) for t in selected[:3]]
            if None in k or None in im or min(*k, *im) < lo:
                continue
            packets = []
            for i, (stamp, t, c) in enumerate(zip(selected[:3], k[:3], im, strict=True)):
                jpeg, frame = images[c]
                if frame != cal["frame"]:
                    raise ValueError("Mismatched optical frame")
                if c not in cache:
                    with Image.open(BytesIO(jpeg)) as img:
                        cache[c] = np.asarray(img.convert("RGB"))
                packets.append((i * 200_000_000, poses[t], scans[stamp], cache[c], radar))
            cache = {c: cache[c] for c in im}
            u = _controls(poses[k[0]], poses[k[2]], (k[2] - k[0]) * 1e-9)
            x = features(packets, cal)
            p = project_history(packets, u)
            y = np.stack(
                [
                    _label(scans[s], poses[o], poses[k[2]], m)
                    for s, o, m in zip(selected[3:], k[3:], u, strict=True)
                ]
            )
            ns = [min(*k, *im) - origin, anchor - origin, selected[-1] - origin]
            rows.append(
                (ns, x.astype("f2"), p.astype("f2"), u, y.astype("u1"), np.array(selected) - anchor)
            )
        if len(rows) < 5:
            raise ValueError(f"Insufficient windows for {key}")
        ns, x, p, u, y, dt = map(np.stack, zip(*rows, strict=True))
        validate(ns, bounds)
        meta["found"][key] = {
            "windows": len(ns),
            "bounds_s": bounds,
            "target_jitter_ms": float(np.max(abs(dt[:, 3:] * 1e-6 - np.array(HORIZONS) * 1000))),
            "actual_s": [float(ns.min() * 1e-9), float(ns.max() * 1e-9)],
        }
        np.savez_compressed(
            out / f"{key}.npz", ns=ns, x=x, p=p, u=u, y=y, source=meta["source_sha256"], role=key
        )
    (out / f"{role}.json").write_text(json.dumps(meta, indent=2))
    return meta


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--role", choices=ROLES, required=True)
    print(json.dumps(extract(**vars(parser.parse_args())), indent=2))
