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
"""Build a local, metric EVE multi-view training set without uploading the MCAP."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from .log_scene import _default_odometry, _mounts, _odometry, _pose_at, _rectified, _window, _xyz
from .sensor_log import stamp_ns


def prepare(
    source,
    out,
    start=7.5,
    duration=15.0,
    cameras=("nn", "nw", "ne"),
    lidar="/lidar_cc/velodyne_points",
    stride=1,
):
    if start < 0 or duration <= 0 or stride < 1 or not cameras:
        raise ValueError("Invalid capture window, stride or cameras")
    out = Path(out)
    out.mkdir(exist_ok=True, parents=True)
    odom = _default_odometry(source)
    poses = {}
    for _, m, _ in _window(source, {odom: "nav_msgs/msg/Odometry"}, start, duration, 1_000_000_000):
        poses[stamp_ns(m)] = _odometry(m)
        body = m.child_frame_id.strip("/")
    stamps = sorted(poses)
    if len(stamps) < 2:
        raise ValueError("Missing motion estimates")
    mounts = _mounts(source, body)
    topics = {lidar: "sensor_msgs/msg/PointCloud2"}
    for c in cameras:
        topics[f"/camera_pano_{c}/camera_info"] = "sensor_msgs/msg/CameraInfo"
        topics[f"/camera_pano_{c}/image_rect_compressed"] = "sensor_msgs/msg/CompressedImage"
        (out / "images" / c).mkdir(exist_ok=True, parents=True)
    frames = []
    info = {}
    count = dict.fromkeys(cameras, 0)
    scans = []
    for topic, m, _ in _window(source, topics, start, duration, 0):
        ns = stamp_ns(m)
        c = topic.split("/")[1][-2:]
        if topic.endswith("camera_info"):
            if c not in info:
                K, C = _rectified(m)
                info[c] = (K, C, m.width, m.height)
            continue
        rig = _pose_at(poses, stamps, ns, 350_000_000)
        if rig is None:
            continue
        if topic == lidar:
            points = _xyz(m)
            T = mounts[m.header.frame_id.strip("/")]
            q = points @ T[:3, :3].T + T[:3, 3]
            mask = ((np.abs(q[:, 0]) > 2.65) | (np.abs(q[:, 1]) > 1.3)) & (
                np.sum(q * q, axis=1) < 75**2
            )
            scans.append((ns, rig, q[mask].astype("f4")))
            continue
        count[c] += 1
        if (count[c] - 1) % stride:
            continue
        data = bytes(m.data)
        if not data.startswith(b"\xff\xd8"):
            raise ValueError("Expected rectified JPEG input")
        rel = f"{c}/{count[c]:05d}.jpg"
        (out / "images" / rel).write_bytes(data)
        frames.append((rel, ns, rig, mounts[m.header.frame_id.strip("/")]))
    if not scans or set(info) != set(cameras) or any(not v for v in count.values()):
        raise ValueError("Incomplete camera or LiDAR stream")
    origin = scans[0][1][:3, 3]
    end = scans[-1][1][:3, 3]
    x, y = (end - origin)[:2]
    if np.hypot(x, y) < 3:
        raise ValueError("Choose a moving stretch of road")
    x, y = np.array([x, y]) / np.hypot(x, y)
    local = np.eye(4)
    local[:3, :3] = [[x, y, 0], [-y, x, 0], [0, 0, 1]]
    local[:3, 3] = -local[:3, :3] @ origin
    first = scans[0][0]
    rows = []
    for name, ns, rig, cam in sorted(frames, key=lambda row: row[1]):
        K, C, w, h = info[name.split("/")[0]]
        rows.append(
            {
                "name": name,
                "t": (ns - first) * 1e-9,
                "K": K.tolist(),
                "width": w,
                "height": h,
                "c2w": (local @ rig @ cam @ C).tolist(),
                "body": (local @ rig).tolist(),
            }
        )
    (out / "capture.json").write_text(json.dumps(rows))
    path = np.array([local @ v[1] for v in scans])
    pts = np.concatenate(
        [p @ M[:3, :3].T + M[:3, 3] for M, (_, _, p) in zip(path, scans, strict=True)]
    )
    np.savez(
        out / "lidar.npz",
        points=pts.astype("f4"),
        counts=[len(p) for _, _, p in scans],
        times=[(t - first) * 1e-9 for t, _, _ in scans],
        poses=path,
    )
    print("Images", len(rows), "scans", len(scans), "length", np.linalg.norm(end - origin))
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--start", type=float, default=7.5)
    parser.add_argument("--duration", type=float, default=15.0)
    parser.add_argument("--cameras", nargs="+", default=["nn", "nw", "ne"])
    parser.add_argument("--stride", type=int, default=1)
    prepare(**vars(parser.parse_args()))
