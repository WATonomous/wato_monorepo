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
"""Compare two declared, matched ROS 2 MCAP windows without starting either simulator."""

from __future__ import annotations

import argparse
import json
import math
import re
from io import BytesIO
from pathlib import Path

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
from PIL import Image

from .record import sha
from .ros import COMMAND_TOPIC
from .sensor_log import decode_scan

TOPICS = {
    "carla": {
        "clock": "/clock",
        "odom": "/ego/odom",
        "command": "/carla/ackermann_control/command",
        "lidar": "/carla/top_lidar/points",
        "camera": "/carla/camera_publisher/front_camera/image_raw",
    },
    "watosim": {
        "clock": "/clock",
        "odom": "/world_modeling/slam/odometry",
        "command": COMMAND_TOPIC,
        "lidar": "/lidar_cc/velodyne_points",
        "camera": "/camera_pano_nn/image_rect_compressed",
    },
}
TYPES = {
    "clock": "rosgraph_msgs/msg/Clock",
    "odom": "nav_msgs/msg/Odometry",
    "command": "ackermann_msgs/msg/AckermannDriveStamped",
    "lidar": "sensor_msgs/msg/PointCloud2",
}
MATCH = {"scenario_sha256", "controller_sha256", "map", "seed", "duration_s", "camera_hz"}
FIELDS = MATCH | {"source", "mcap", "sha256", "start_ns", "to_map"}
LIMITS = {
    "position_m": 1.0,
    "yaw_rad": 0.12,
    "speed_mps": 0.6,
    "target_speed_mps": 0.6,
    "steering_rad": 0.08,
}


def _require(condition, reason):
    if not condition:
        raise ValueError(reason)


def _unique(items):
    result = {}
    for key, value in items:
        _require(key not in result, f"Duplicate manifest key {key}")
        result[key] = value
    return result


def _manifest(path, source):
    cfg = json.loads(path.read_text(), object_pairs_hook=_unique)
    _require(
        isinstance(cfg, dict) and set(cfg) - {"topics"} == FIELDS,
        f"{source} manifest fields differ from contract",
    )
    _require(cfg["source"] == source, f"Expected {source} manifest")
    for key in ("sha256", "scenario_sha256", "controller_sha256"):
        _require(
            isinstance(cfg[key], str) and re.fullmatch("[0-9a-f]{64}", cfg[key]), f"Invalid {key}"
        )
    for key in ("start_ns", "seed", "duration_s", "camera_hz"):
        _require(type(cfg[key]) is int and cfg[key] >= 0, f"Invalid {key}")
    _require(
        2 <= cfg["duration_s"] <= 3600 and cfg["camera_hz"] <= 120,
        "Invalid duration or camera rate",
    )
    _require(isinstance(cfg["map"], str) and cfg["map"].strip(), "Map identity required")
    transform = cfg["to_map"]
    _require(
        isinstance(transform, list)
        and len(transform) == 3
        and all(type(x) in (float, int) and math.isfinite(x) for x in transform),
        "Expected finite [x,y,yaw] registration",
    )
    mapping = cfg.get("topics", {})
    _require(
        isinstance(mapping, dict) and set(mapping) <= set(TOPICS[source]), "Unknown topic role"
    )
    topics = TOPICS[source] | mapping
    if not cfg["camera_hz"]:
        _require("camera" not in mapping, "Camera topic declared with camera disabled")
        topics.pop("camera")
    _require(
        all(isinstance(t, str) and t.startswith("/") for t in topics.values())
        and len(set(topics.values())) == len(topics),
        "Invalid or aliased topics",
    )
    _require(isinstance(cfg["mcap"], str) and cfg["mcap"].endswith(".mcap"), "Expected MCAP file")
    recording = path.parent / cfg["mcap"]
    _require(sha(recording) == cfg["sha256"], f"{source} recording SHA-256 mismatch")
    return cfg, topics, recording


def _values(key, msg, source):
    if key == "odom":
        frame = "odom" if source == "carla" else "map"
        _require(
            msg.header.frame_id == frame and msg.child_frame_id == "base_footprint",
            "Unexpected odometry frames",
        )
        p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
        _require(abs(math.hypot(q.x, q.y, q.z, q.w) - 1) < 1e-3, "Invalid quaternion")
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return p.x, p.y, yaw, math.hypot(v.x, v.y)
    if key == "command":
        return msg.drive.speed, msg.drive.steering_angle
    if key == "lidar":
        points = decode_scan(msg).points
        xy = points[np.hypot(*points[:, :2].T) > 0.1, :2]
        _require(len(xy) > 0, "Empty LiDAR scan")
        sectors = np.floor(np.arctan2(xy[:, 1], xy[:, 0]) * 18 / math.pi).astype(int) % 36
        return len(xy), len(np.unique(sectors)) / 36
    if key == "camera":
        if source == "carla":
            _require(
                msg.encoding in ("bgra8", "rgb8", "bgr8", "rgba8")
                and msg.height > 0
                and msg.width > 0
                and msg.step >= (4 if msg.encoding in ("bgra8", "rgba8") else 3) * msg.width
                and len(msg.data) == msg.step * msg.height,
                "Invalid raw camera frame",
            )
            return msg.width, msg.height
        with Image.open(BytesIO(bytes(msg.data))) as im:
            im.load()
            return im.size
    return ()


def _read(cfg, topics, recording):
    role = {v: k for k, v in topics.items()}
    source = cfg["source"]
    typ = TYPES | {
        "camera": "sensor_msgs/msg/" + ("Image" if source == "carla" else "CompressedImage")
    }
    samples = {k: [] for k in topics}
    previous = {}
    with recording.open("rb") as f:
        reader = make_reader(f, decoder_factories=[DecoderFactory()], validate_crcs=True)
        _require(reader.get_header().profile == "ros2", "Expected ROS 2 MCAP")
        for row in reader.iter_decoded_messages(topics=list(role), log_time_order=False):
            key = role[row.channel.topic]
            _require(
                row.schema.name == typ[key] and row.channel.message_encoding == "cdr",
                f"{source} wrong schema for {key}",
            )
            msg = row.decoded_message
            stamp = msg.clock if key == "clock" else msg.header.stamp
            _require(stamp.sec >= 0 and 0 <= stamp.nanosec < 10**9, "Invalid ROS stamp")
            t = stamp.sec * 10**9 + stamp.nanosec
            _require(t > previous.get(key, -1), f"{source} nonmonotonic {key}")
            previous[key] = t
            elapsed = (t - cfg["start_ns"]) * 1e-9
            if 0 <= elapsed <= cfg["duration_s"] + 1e-10:
                samples[key].append((elapsed, *_values(key, msg, source)))
    result = {}
    for key, rows in samples.items():
        _require(len(rows) >= 3, f"{source} missing or insufficient {key}")
        result[key] = np.asarray(rows, dtype=float)
        _require(np.isfinite(result[key]).all(), f"Nonfinite {key}")
    return result


def _summarize(cfg, topics, data, reasons):
    source = cfg["source"]
    summary = {"manifest": cfg, "topics": topics, "streams": {}}
    for key, a in data.items():
        t = a[:, 0]
        gaps = np.diff(t)
        hz = float((len(t) - 1) / (t[-1] - t[0]))
        edge = float(max(t[0], cfg["duration_s"] - t[-1]))
        stats = {"count": len(t), "hz": hz, "max_gap_s": float(max(gaps)), "edge_loss_s": edge}
        summary["streams"][key] = stats
        expected = {
            "clock": 60,
            "odom": 50 if source == "carla" else 60,
            "lidar": 15,
            "camera": cfg["camera_hz"],
        }.get(key)
        if expected and abs(hz / expected - 1) > 0.10:
            reasons.append(f"{source} {key} off nominal rate")
        if key == "command" and hz < 9.99:
            reasons.append(f"{source} command below 10 Hz")
        if max(gaps) * hz > 2.1 or edge * hz > 1.3:
            reasons.append(f"{source} {key} coverage gap")
        if key == "odom":
            stats["path_m"] = float(np.linalg.norm(np.diff(a[:, 1:3], axis=0), axis=1).sum())
            if stats["path_m"] < 1:
                reasons.append(f"{source} under one metre of motion")
        if key == "lidar":
            stats["median_points"] = float(np.median(a[:, 1]))
            stats["mean_azimuth_coverage"] = float(np.mean(a[:, 2]))
            if stats["mean_azimuth_coverage"] < 0.5:
                reasons.append(f"{source} sparse LiDAR azimuth coverage")
        if key == "camera":
            _require(np.all(a[:, 1:] == a[0, 1:]), "Camera dimensions changed")
            stats["resolution"] = a[0, 1:].astype(int).tolist()
    return summary


def _state(data, cfg, t):
    odom, cmd = data["odom"], data["command"]
    tx, ty, angle = cfg["to_map"]
    c, s = math.cos(angle), math.sin(angle)
    x, y, yaw, v = odom[:, 1:].T
    poses = [
        np.interp(t, odom[:, 0], f)
        for f in (tx + c * x - s * y, ty + s * x + c * y, np.unwrap(yaw) + angle, v)
    ]
    held = np.searchsorted(cmd[:, 0], t, side="right") - 1
    return np.column_stack([*poses, cmd[held, 1:]])


def _skew(a, b):
    """Time to nearest observation in the other stream, without clock fitting."""
    i = np.searchsorted(b, a)
    return np.minimum(abs(b[np.maximum(i - 1, 0)] - a), abs(b[np.minimum(i, len(b) - 1)] - a))


def _compare(reference, candidate):
    runs = [
        _manifest(Path(path), name) for path, name in ((reference, "carla"), (candidate, "watosim"))
    ]
    base, trial = (r[0] for r in runs)
    _require(base["sha256"] != trial["sha256"], "Identical MCAP input")
    for key in sorted(MATCH):
        _require(base[key] == trial[key], f"Mismatched {key}")
    data = [_read(*run) for run in runs]
    reasons = []
    a, b = [
        _summarize(cfg, mapping, streams, reasons)
        for (cfg, mapping, _), streams in zip(runs, data, strict=True)
    ]
    skew = {}
    for key in data[0]:
        left, right = a["streams"][key], b["streams"][key]
        t0, t1 = (stream[key][:, 0] for stream in data)
        skew[key] = float(np.quantile(np.r_[_skew(t0, t1), _skew(t1, t0)], 0.95))
        if skew[key] > 0.55 / min(left["hz"], right["hz"]):
            reasons.append(f"{key} timestamps diverge")
        if key != "odom" and abs(right["hz"] / left["hz"] - 1) > 0.10:
            reasons.append(f"{key} rates diverge")
        if key == "camera" and left["resolution"] != right["resolution"]:
            reasons.append("Camera dimensions differ")
        if key == "lidar":
            if abs(right["mean_azimuth_coverage"] - left["mean_azimuth_coverage"]) > 0.15:
                reasons.append("LiDAR azimuth coverage differs")
            if not 0.5 <= right["median_points"] / left["median_points"] <= 2:
                reasons.append("LiDAR return counts differ")
    timelines = [stream[key][:, 0] for stream in data for key in ("odom", "command", "clock")]
    lo = max(t[0] for t in timelines)
    hi = min(t[-1] for t in timelines)
    _require(hi - lo >= 0.85 * base["duration_s"], "Insufficient shared timeline")
    t = np.arange(math.ceil(lo * 20), math.floor(hi * 20) + 1) / 20
    grid_count = len(t)
    # Inspect every native command and pose time too. A short-lived steering
    # error between regular samples must remain visible in the peak.
    t = np.unique(
        np.concatenate([t, *[stream[k][:, 0] for stream in data for k in ("odom", "command")]])
    )
    t = t[(t >= lo) & (t <= hi)]
    x, y, yaw, v, speed, steer = (_state(data[1], trial, t) - _state(data[0], base, t)).T
    metrics = {}
    for key, d in zip(
        LIMITS, (np.hypot(x, y), np.arctan2(np.sin(yaw), np.cos(yaw)), v, speed, steer), strict=True
    ):
        peak = float(np.max(abs(d)))
        metrics[key] = {"rms": float(np.sqrt(np.mean(d * d))), "peak": peak, "limit": LIMITS[key]}
        if peak > LIMITS[key]:
            reasons.append(f"{key} exceeds limit")
    return {
        "passed": not reasons,
        "status": "failed" if reasons else "passed",
        "reasons": reasons,
        "carla": a,
        "watosim": b,
        "policy": "wato-bridge-v1",
        "skew_p95_s": skew,
        "samples_20hz": grid_count,
        "comparison_samples": len(t),
        "errors": metrics,
    }


def compare(reference, candidate):
    """Invalid inputs always yield an explicit failure and a diagnostic."""
    try:
        report = _compare(reference, candidate)
        json.dumps(report, allow_nan=False)
        return report
    except Exception as exc:
        return {"passed": False, "status": "invalid", "reasons": [f"{type(exc).__name__}: {exc}"]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("carla", type=Path)
    parser.add_argument("watosim", type=Path)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    report = compare(args.carla, args.watosim)
    payload = json.dumps(report, indent=2, allow_nan=False, sort_keys=True)
    if args.out:
        if args.out.suffix != ".json" or args.out.resolve() in (
            args.carla.resolve(),
            args.watosim.resolve(),
        ):
            parser.error("Choose a separate .json report file")
        args.out.write_text(payload + "\n")
    print(payload)
    return {"passed": 0, "failed": 1, "invalid": 2}[report["status"]]


if __name__ == "__main__":
    raise SystemExit(main())
