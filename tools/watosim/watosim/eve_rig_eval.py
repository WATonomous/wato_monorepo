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
"""Evaluate the calibrated rig on the source recording and decode a simulator MCAP."""

import argparse
import json
from io import BytesIO
from itertools import groupby
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
from PIL import Image

from .eve_rig import CLOUD, EveRig, cast, rigid
from .eve_rig_calibration import LIDARS, VIEWS
from .log_scene import _window
from .sensor_log import stamp_ns


def inspect(path):
    """Verify the actual CDR stream, including coverage masks and point organization."""
    common = {"/tf", "/clock"}
    common.update(f"/{k}/velodyne_points" for k in LIDARS)
    common.update(
        f"/{k}/{suffix}"
        for k in VIEWS
        for suffix in ("image_rect_compressed", "valid_compressed", "camera_info")
    )
    counts = {k: [] for k in (*VIEWS, *LIDARS)}
    with path.open("rb") as f:
        r = make_reader(f, decoder_factories=[DecoderFactory()], validate_crcs=True)
        frames = 0
        messages = 0
        first = None
        for ns, rows in groupby(r.iter_decoded_messages(), key=lambda row: row.message.log_time):
            if first is None:
                first = ns
            frames += 1
            stream = {}
            for _, channel, record, msg in rows:
                messages += 1
                topic = channel.topic
                if topic in stream or record.publish_time != ns:
                    raise ValueError("Duplicate or asynchronous publication")
                if topic == "/clock":
                    if msg.clock.sec * 10**9 + msg.clock.nanosec != ns:
                        raise ValueError("Clock mismatch")
                elif topic.startswith("/tf"):
                    if any(stamp_ns(m) != ns for m in msg.transforms):
                        raise ValueError("Transform stamp mismatch")
                elif stamp_ns(msg) != ns or msg.header.frame_id != topic.split("/")[1]:
                    raise ValueError("Sensor frame or stamp mismatch")
                stream[topic] = msg
            if set(stream) != common | ({"/tf_static"} if ns == first else set()):
                raise ValueError("Incomplete synchronized rig frame")
            for name in VIEWS:
                info = stream[f"/{name}/camera_info"]
                rgb = np.array(Image.open(BytesIO(stream[f"/{name}/image_rect_compressed"].data)))
                mask = np.array(Image.open(BytesIO(stream[f"/{name}/valid_compressed"].data)))
                if (
                    mask.shape != (info.height, info.width)
                    or rgb.shape != (*mask.shape, 3)
                    or not np.isin(mask, [0, 255]).all()
                    or np.any(rgb[mask == 0])
                ):
                    raise ValueError("Invalid masked image")
                counts[name].append(float((mask > 0).mean()))
            for name in LIDARS:
                m = stream[f"/{name}/velodyne_points"]
                if (
                    m.width != (32 if name == "lidar_cc" else 16)
                    or m.height != 912
                    or m.point_step != 22
                ):
                    raise ValueError("Unexpected scan dimensions")
                a = np.frombuffer(m.data, CLOUD).reshape(m.height, m.width)
                if not np.all(a["ring"] == np.arange(m.width)):
                    raise ValueError("Unexpected ring order")
                finite = np.stack([np.isfinite(a[k]) for k in "xyz"])
                if not np.all(finite == finite[0]):
                    raise ValueError("Partial laser return")
                counts[name].append(float(finite.mean()))
    if not frames:
        raise ValueError("Empty MCAP")
    return {
        "frames": frames,
        "messages": messages,
        "duration_s": (ns - first) / 1e9,
        "mean_valid_fraction": {k: float(np.mean(v)) for k, v in counts.items()},
    }


def acquisition(log, targets):
    """Pair nearest mirror scans to RGB target times via the tile's original time origin."""
    topics = {f"/{k}/velodyne_points": "sensor_msgs/msg/PointCloud2" for k in LIDARS}
    first = None
    pairs = {k: [None] * len(targets) for k in LIDARS[1:]}
    for topic, msg, _ in _window(log, topics, 7.5, 15.0, 0):
        name = topic.split("/")[1]
        if name == "lidar_cc" and first is None:
            first = stamp_ns(msg)
        if first is None or name == "lidar_cc":
            continue
        t = (stamp_ns(msg) - first) / 1e9
        j = np.argmin(abs(targets - t))
        old = pairs[name][j]
        if old is None or abs(t - targets[j]) < abs(old[0] - targets[j]):
            if msg.point_step != CLOUD.itemsize or msg.is_bigendian:
                raise ValueError("Unexpected Velodyne packet layout")
            pairs[name][j] = (t, np.frombuffer(msg.data, CLOUD))
    for scans in pairs.values():
        if any(
            scan is None or abs(scan[0] - t) > 0.05 for scan, t in zip(scans, targets, strict=True)
        ):
            raise ValueError("Missing mirror scan near an appearance holdout")
    return pairs


def _pose(tile):
    with np.load(tile / "path.npz") as d:
        path, times = d["points"], d["times"]
    direction = np.gradient(path, times, axis=0)
    yaws = np.unwrap(np.arctan2(direction[:, 1], direction[:, 0]))

    def pose(t):
        pos = [np.interp(t, times, c) for c in path.T]
        return rigid(pos, [0, 0, np.interp(t, times, yaws)])

    return pose


def _mirror(rig, name, scans, pose):
    errors = []
    total = 0
    for t, points in scans:
        xyz = np.stack([points[k] for k in "xyz"], axis=-1)
        observed = np.linalg.norm(xyz, axis=1)
        # Restrict self hits and out-of-range rays. Retain misses in the denominator.
        ids = (observed > 2.65) & (observed < 65.0)
        total += int(ids.sum())
        x, y, _ = xyz[ids].T
        rays = rig.beams[name]
        predicted = cast(rig.lidar, rig.mounts[name], pose(t), rays)
        row = np.rint(-np.arctan2(y, x) * len(rays) / (2 * np.pi)).astype(int) % len(rays)
        est = predicted[row, points["ring"][ids]]
        delta = np.abs(est - observed[ids])
        errors.append(delta[np.isfinite(delta)])
    e = np.concatenate(errors)
    return {
        "scans": len(scans),
        "recorded_in_range": total,
        "paired": len(e),
        "paired_fraction": len(e) / total,
        "median_abs_m": float(np.median(e)),
        "p90_abs_m": float(np.percentile(e, 90)),
        "within_1m_all": float((e < 1).sum() / total),
    }


def evaluate(tile, private, log):
    from .cpu_view import PreviewScene
    from .tile_lidar import TileLidar

    with np.load(private / "scene.npz") as scene:
        mask = scene["holdout"]
        names, times, views = (scene[k][mask] for k in ("names", "times", "poses"))
    if len(times) != 10 or any(not n.startswith("images/nn/") for n in names):
        raise ValueError("Expected the ten Ring Road RGB holdouts")
    pairs = acquisition(log, times)
    pose = _pose(tile)
    with TemporaryDirectory() as tmp:
        rig = EveRig(TileLidar(tile), PreviewScene(tile / "scene.ply", Path(tmp)), 480)
        scores = {}
        for label in ("registered", "path"):
            coverage = []
            psnr = []
            for t, view, name in zip(times, views, names, strict=True):
                # Path times reference sweep stamps. The tile placed poses at sweep centres.
                if label == "path":
                    view = pose(t + 0.025) @ rig.mounts["camera_pano_nn"]
                pred, valid = rig.image("camera_pano_nn", view, {})
                with Image.open(private / name) as f:
                    rgb = np.array(f.resize((480, 384), Image.Resampling.BOX), float)
                coverage.append(float(valid.mean()))
                if valid.any():
                    psnr.append(
                        float(-10 * np.log10(np.mean(((pred[valid] - rgb[valid]) / 255) ** 2)))
                    )
            scores[label] = {
                "count": len(psnr),
                "valid_fraction": float(np.mean(coverage)),
                "masked_psnr_db": float(np.mean(psnr)),
            }
        scores.update({k: _mirror(rig, k, scans, pose) for k, scans in pairs.items()})
    return scores


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("bag", type=Path)
    p.add_argument("--private", type=Path)
    p.add_argument("--log", type=Path)
    p.add_argument("--tile", type=Path, default=Path("ring-road"))
    args = p.parse_args()
    if bool(args.log) != bool(args.private):
        p.error("Provide both the original MCAP and the private fitted tile")
    result = {"export": inspect(args.bag)}
    if args.log:
        result["same_drive"] = evaluate(args.tile, args.private, args.log)
    print(json.dumps(result, indent=2, allow_nan=False))
