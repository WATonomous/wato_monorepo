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
"""Check a shadow forecast against later LiDAR observations in a simulator MCAP."""

import argparse
import json
from collections import deque
from pathlib import Path

import torch
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

from .forecast import DT_NS, ShadowForecast, _score, lidar_bev
from .record import sha
from .sensor_log import decode_pose, decode_scan, stamp_ns

ODOM = "/world_modeling/slam/odometry"
LIDAR = "/lidar_cc/velodyne_points"


def observations(path):
    """Join at the sensor's capture stamp, even for a delayed scan."""
    history = {}
    previous = -1
    with Path(path).open("rb") as stream:
        reader = make_reader(stream, decoder_factories=[DecoderFactory()], validate_crcs=True)
        for row in reader.iter_decoded_messages(topics=[ODOM, LIDAR]):
            msg = row.decoded_message
            t = stamp_ns(msg)
            if row.channel.topic == ODOM:
                history[t] = decode_pose(msg)
                # The v0.1 scenario format permits up to 600 ticks of latency.
                while len(history) > 602:
                    del history[next(iter(history))]
            else:
                if t <= previous:
                    raise ValueError("Expected strictly increasing LiDAR capture stamps")
                if t not in history:
                    raise ValueError(f"No matching capture-time odometry for LiDAR at {t} ns")
                previous = t
                yield decode_scan(msg), history[t]


def evaluate(path, checkpoint, device="cpu"):
    predictor = ShadowForecast(checkpoint, device)
    pending = deque()
    totals = {k: dict.fromkeys(("tp", "fp", "fn"), 0) for k in ("model", "persistence")}
    scans = predictions = windows = visible = 0
    for scan, pose in observations(path):
        scans += 1
        # Compare only predictions made before this frame was observed.
        while pending and pending[0][0] <= scan.time_ns + 1:
            due, anchor, pred, prior = pending.popleft()
            if abs(scan.time_ns - due) > 1:
                continue
            future = torch.from_numpy(lidar_bev(scan, pose, anchor)[None])
            windows += 1
            visible += int(future[:, 1].sum())
            for key, grid in (("model", pred), ("persistence", prior)):
                counts = _score(torch.from_numpy(grid[None]), future)
                for name in totals[key]:
                    totals[key][name] += counts[name]
        scores = predictor.update(scan, pose)
        if scores is not None:
            predictions += 1
            prior = lidar_bev(scan, pose, pose)[0].astype(bool)
            pending.append((scan.time_ns + 2 * DT_NS, pose, scores >= 0.5, prior))
    if not windows:
        raise ValueError("No complete 0.8 s history and target windows. Check topics and rates")
    for counts in totals.values():
        union = sum(counts.values())
        counts["iou"] = counts["tp"] / union if union else None
    return {
        "mcap_sha256": sha(path),
        "model_sha256": sha(checkpoint),
        "scans": scans,
        "predictions": predictions,
        "evaluated_windows": windows,
        "observed_cells": visible,
        "horizon_s": 0.4,
        **totals,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("checkpoint", type=Path)
    parser.add_argument("--device", choices=("cpu", "cuda"), default="cpu")
    args = parser.parse_args()
    if args.device == "cpu":
        torch.set_num_threads(min(torch.get_num_threads(), 4))
    try:
        print(json.dumps(evaluate(args.recording, args.checkpoint, args.device), indent=2))
    except (ValueError, RuntimeError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
