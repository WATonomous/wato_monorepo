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
"""Make private, temporally separated training windows from an EVE recording."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from bisect import bisect_right
from io import BytesIO
from pathlib import Path

import numpy as np
from mcap.reader import make_reader
from PIL import Image

from .branch_data import HORIZONS, align, features, returns, rollouts
from .dynamics import WHEELBASE
from .log_scene import _default_odometry, _mounts, _odometry, _rectified, _window, _xyz
from .sensor_log import stamp_ns
from .types import Pose

# Original Ring Road tile is near the start of the log. Keep it out of training.
# Split by the entire source interval, from earliest feature to final label.
SPLITS = {"test": (0, 9), "validation": (13, 18), "train": (21, 39)}
OFFSETS = np.array([-2, -1, 0, 2, 4, 6])
ROOF = "/lidar_cc/velodyne_points"
FRONT = "/camera_pano_nn/image_rect_compressed"
INFO = "/camera_pano_nn/camera_info"


def _past(times, t, age):
    i = bisect_right(times, t) - 1
    if i < 0 or t - times[i] > age:
        return None
    return times[i]


def _source(file, *, offset_s=0):
    """Read the default source window, or an independent exploratory roof interval."""
    if type(offset_s) is not int or (offset_s != 0 and offset_s < 41):
        raise ValueError("Expected an independent integer source offset")
    with file.open("rb") as stream:
        summary = make_reader(stream).get_summary()
        if not summary or not summary.statistics:
            raise ValueError("Indexed MCAP required")
        radar = [c.topic for c in summary.channels.values() if "radar" in c.topic.lower()]
        if not {ROOF, FRONT, INFO} <= {c.topic for c in summary.channels.values()}:
            raise ValueError("Expected roof LiDAR and rectified front camera with calibration")
        stream.seek(0)
        checksum = hashlib.sha256()
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            checksum.update(chunk)
        digest = checksum.hexdigest()
    mounts = _mounts(file, "base_footprint")
    odom = _default_odometry(file)
    topics = {
        ROOF: "sensor_msgs/msg/PointCloud2",
        FRONT: "sensor_msgs/msg/CompressedImage",
        INFO: "sensor_msgs/msg/CameraInfo",
        odom: "nav_msgs/msg/Odometry",
    }
    scans, images, poses, cal = {}, {}, {}, None
    origin = None
    if offset_s:
        first = next(_window(file, {ROOF: topics[ROOF]}, 0, 2.0, 0), None)
        if first is None:
            raise ValueError("Missing initial roof stamp")
        origin = stamp_ns(first[1]) + offset_s * 10**9
    pad = 10**9 if offset_s else 0
    for topic, msg, _ in _window(file, topics, offset_s, 39.2, pad):
        t = stamp_ns(msg)
        if origin is not None and not origin <= t < origin + 39 * 10**9:
            continue
        if topic == odom:
            if msg.child_frame_id.strip("/") != "base_footprint":
                raise ValueError("Expected odometry for base_footprint")
            p, (w, x, y, z) = _odometry(msg)
            yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
            poses[t] = Pose(float(p[0]), float(p[1]), yaw, 0.0)
        elif topic == FRONT:
            images[t] = (bytes(msg.data), msg.header.frame_id.strip("/"))
        elif topic == INFO:
            if cal is None:
                k, correction = _rectified(msg)
                frame = msg.header.frame_id.strip("/")
                cal = {
                    "width": msg.width,
                    "height": msg.height,
                    "K": k,
                    "T_body_from_camera": mounts[frame] @ correction,
                    "frame": frame,
                }
        elif topic == ROOF:
            mount = mounts[msg.header.frame_id.strip("/")]
            pts = _xyz(msg) @ mount[:3, :3].T + mount[:3, 3]
            keep = (np.abs(pts[:, 0]) > 2.65) | (np.abs(pts[:, 1]) > 1.3)
            keep &= (
                (pts[:, 2] >= 0.18)
                & (pts[:, 2] < 2.58)
                & (np.abs(pts[:, 1]) < 25)
                & (np.abs(pts[:, 0]) < 48)
            )
            scans[t] = pts[keep].astype("f")
    if not (images and cal and scans and poses):
        raise ValueError("Insufficient camera, scan or odometry coverage")
    return (
        scans,
        images,
        poses,
        cal,
        {
            "source_sha256": digest,
            **({"offset_s": offset_s, "origin_ns": origin} if offset_s else {}),
            "odom": odom,
            "radar_topics": radar,
            "raw_scans": len(scans),
            "raw_images": len(images),
            "raw_odometry": len(poses),
        },
    )


def _controls(a, b, dt):
    speed = math.hypot(b.x - a.x, b.y - a.y) / dt
    yaw_rate = math.remainder(b.yaw - a.yaw, 2 * math.pi) / dt
    steer = math.atan(WHEELBASE * yaw_rate / max(speed, 0.5))
    return rollouts(min(speed, 25.0), float(np.clip(steer, -0.54, 0.54)))[0]


def _label(xyz, future_pose, origin, move):
    # The actual future pose registers only the measured label. The query frame
    # comes from an extrapolation based on history, identically for all models.
    observed = align(xyz, future_pose, origin)
    return returns(align(observed, Pose(0.0, 0.0, 0.0, 0.0), Pose(*move[:4])))


def extract(source: Path, out: Path):
    scans, images, poses, cal, report = _source(source)
    epoch = min(scans)
    times, cam_times, odom_times = map(sorted, (scans, images, poses))
    empty = np.empty((0, 4), dtype="f")
    # Select a scan on or before each 5 Hz cut. Camera and pose must predate
    # their matched scan. The bounds on source ages also guard against gaps.
    items = {}
    for i in range(196):
        cut = epoch + i * 200_000_000
        t = _past(times, cut, 60_000_000)
        if t is None:
            continue
        k = _past(odom_times, t, 20_000_000)
        im = _past(cam_times, t, 100_000_000)
        if k is None or im is None:
            continue
        jpeg, frame = images[im]
        if frame != cal["frame"]:
            raise ValueError("Frame mismatch")
        items[i] = (t, k, im, poses[k], scans[t], jpeg)
    report.update(
        splits={},
        horizons_s=HORIZONS,
        radar_input="missing",
        protocol="past-only camera, roof and odometry by sensor header time",
    )
    fields = {}
    for name, (lo, hi) in SPLITS.items():
        rows = []
        decoded = {}
        for i in sorted(items):
            if any(j not in items for j in i + OFFSETS):
                continue
            window = [items[j] for j in i + OFFSETS]
            first = min(window[0][:3])
            last = window[-1][0]
            if first < epoch + lo * 10**9 or last >= epoch + hi * 10**9:
                continue
            packets = []
            for j, (_t, _k, im, pose, pts, jpeg) in enumerate(window[:3]):
                if im not in decoded:
                    with Image.open(BytesIO(jpeg)) as rgb:
                        decoded[im] = np.asarray(rgb.convert("RGB"))
                packets.append((j * 200_000_000, pose, pts, decoded[im], empty))
            x = features(packets, cal)
            origin = window[2][3]
            u = _controls(window[0][3], origin, (window[2][1] - window[0][1]) * 1e-9)
            y = [_label(w[4], w[3], origin, m) for w, m in zip(window[3:], u, strict=True)]
            dt = [(w[0] - window[2][0]) * 1e-9 for w in window[3:]]
            rows.append(
                (
                    x,
                    u,
                    y,
                    [first - epoch, window[2][0] - epoch, last - epoch],
                    dt,
                    [w[0] - w[2] for w in window[:3]],
                    [w[0] - w[1] for w in window],
                )
            )
        if len(rows) < 8:
            raise ValueError(f"Fewer than 8 complete windows in {name}")
        x, u, y, ns, dt, ages, lag = map(np.stack, zip(*rows, strict=True))
        fields.update(
            {
                name + "_" + k: v
                for k, v in {"x": x.astype("f2"), "u": u, "y": y.astype("u1"), "ns": ns}.items()
            }
        )
        report["splits"][name] = {
            "count": len(x),
            "bounds_s": [lo, hi],
            "source_s": [ns.min() * 1e-9, ns.max() * 1e-9],
            "moving_anchors": int((u[:, 0, 3] > 0.25).sum()),
            "max_target_jitter_ms": 1000 * np.max(abs(dt - HORIZONS)),
            "max_camera_age_ms": np.max(ages) * 1e-6,
            "max_odom_age_ms": np.max(lag) * 1e-6,
        }
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out, **fields, metadata=json.dumps(report))
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("out", type=Path)
    print(json.dumps(extract(**vars(parser.parse_args())), indent=2))
