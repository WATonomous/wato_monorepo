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
"""Attach odometry anchors to visual captures and join them across consecutive MCAPs."""

from __future__ import annotations

import argparse
import json
import re
import shutil
from pathlib import Path

import numpy as np


def anchor(source, folder, start, duration):
    """Recover the exact first accepted scan used by reality_data.prepare."""
    from .log_scene import _default_odometry, _odometry, _pose_at, _window
    from .sensor_log import stamp_ns

    source, folder = Path(source), Path(folder)
    odom = _default_odometry(source)
    poses = {}
    for _, msg, _ in _window(
        source, {odom: "nav_msgs/msg/Odometry"}, start, duration, 1_000_000_000
    ):
        poses[stamp_ns(msg)] = _odometry(msg)
    roof = {"/lidar_cc/velodyne_points": "sensor_msgs/msg/PointCloud2"}
    for _, msg, _ in _window(source, roof, start, duration, 0):
        ns = stamp_ns(msg)
        raw = _pose_at(poses, sorted(poses), ns, 350_000_000)
        if raw is None:
            continue
        with np.load(folder / "lidar.npz", allow_pickle=False) as data:
            transform = raw @ np.linalg.inv(data["poses"][0])
        config = {"ns": ns, "world_from_local": transform.tolist()}
        with (folder / "anchor.json").open("x") as target:
            json.dump(config, target, indent=2)
        return config
    raise ValueError("No aligned first scan in this capture")


def join(first, second, output):
    """Combine two non-overlapping calibration sets with a continuous odometry clock.

    Use a fresh output folder. Fail closed on a pose reset or a gap of half a
    second. Scene points remain in the first local coordinate system.
    """
    first, second, output = map(Path, (first, second, output))
    stamps = [json.loads((q / "anchor.json").read_text()) for q in (first, second)]
    delta = (stamps[1]["ns"] - stamps[0]["ns"]) * 1.0e-9
    transform = np.linalg.inv(stamps[0]["world_from_local"]) @ stamps[1]["world_from_local"]
    if (
        transform.shape != (4, 4)
        or not np.allclose(transform[3], [0, 0, 0, 1])
        or not np.isfinite(transform).all()
    ):
        raise ValueError("Bad odometry anchor")
    paths = []
    times = []
    counts = []
    points = []
    frames = []
    for index, (folder, frame, dt) in enumerate(
        ((first, np.eye(4), 0.0), (second, transform, delta))
    ):
        with np.load(folder / "lidar.npz", allow_pickle=False) as data:
            paths.append(frame @ data["poses"])
            times.append(data["times"] + dt)
            counts.append(data["counts"])
            pts = data["points"]
            points.append((pts @ frame[:3, :3].T + frame[:3, 3]).astype("f4"))
        for row in json.loads((folder / "capture.json").read_text()):
            name = row["name"]
            if not re.fullmatch("n[new]/[0-9]{5}[.]jpg", name):
                raise ValueError("Expected a numbered front camera file")
            src = folder / "images" / name
            if not src.is_file() or not src.resolve().is_relative_to(folder.resolve()):
                raise ValueError("Missing frame or frame outside capture")
            row["t"] += dt
            row["body"] = (frame @ row["body"]).tolist()
            row["c2w"] = (frame @ row["c2w"]).tolist()
            row["name"] = f"{src.parent.name}/{index}{src.name}"
            frames.append((src, row))
    gap = times[1][0] - times[0][-1]
    jump = np.linalg.norm(paths[1][0, :3, 3] - paths[0][-1, :3, 3])
    if not 0 < gap <= 0.5 or jump > 0.35 + 22 * gap:
        raise ValueError("Incompatible clock or odometry reset at split")
    if any(np.any(np.diff(t) <= 0) for t in times):
        raise ValueError("Nonmonotonic scans in capture")
    output.mkdir(parents=True, exist_ok=False)
    for src, row in frames:
        dest = output / "images" / row["name"]
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(src, dest)
    rows = sorted((r for _, r in frames), key=lambda r: r["t"])
    (output / "capture.json").write_text(json.dumps(rows))
    np.savez(
        output / "lidar.npz",
        poses=np.vstack(paths),
        times=np.concatenate(times),
        counts=np.concatenate(counts),
        points=np.vstack(points),
    )
    info = {
        "gap_s": float(gap),
        "jump_m": float(jump),
        "views": len(rows),
        "sweeps": len(np.concatenate(times)),
    }
    (output / "join.json").write_text(json.dumps(info, indent=2) + "\n")
    return info


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="action", required=True)
    stamp = sub.add_parser("anchor")
    stamp.add_argument("mcap", type=Path)
    stamp.add_argument("folder", type=Path)
    stamp.add_argument("--start", type=float, required=True)
    stamp.add_argument("--duration", type=float, required=True)
    merge = sub.add_parser("join")
    for name in ("first", "second", "output"):
        merge.add_argument(name, type=Path)
    a = p.parse_args()
    if a.action == "join":
        result = join(a.first, a.second, a.output)
    else:
        result = anchor(a.mcap, a.folder, a.start, a.duration)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
