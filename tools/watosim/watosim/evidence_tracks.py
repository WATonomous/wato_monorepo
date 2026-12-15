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
"""Separate measured track-centre benchmark in the moving LiDAR frame.

This MCAP has detections without ego poses. Positions describe motion relative
to the future sensor, and cannot serve as labels for a world-fixed LiDAR grid.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from collections import defaultdict
from pathlib import Path

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

from .traffic_model import TOPIC

PAST = np.arange(-5, 1) * 0.2
LEADS = np.array([0.4, 0.8, 1.2])
SPLITS = {"train": (0.0, 150.0), "validation": (156.0, 202.0), "test": (208.0, 304.0)}


def read(file):
    tracks = defaultdict(list)
    n = 0
    first = previous = None
    with Path(file).open("rb") as f:
        for row in make_reader(f, decoder_factories=[DecoderFactory()]).iter_decoded_messages(
            topics=[TOPIC]
        ):
            packet = row.decoded_message
            stamp = packet.header.stamp
            ns = stamp.sec * 10**9 + stamp.nanosec
            if first is None:
                first = ns
            if (previous is not None and previous >= ns) or packet.header.frame_id != "lidar_cc":
                raise ValueError("Monotonic LiDAR-frame track arrays required")
            for d in packet.detections:
                if not d.id:
                    continue
                other = d.header.stamp
                if (
                    d.header.frame_id != packet.header.frame_id
                    or other.sec * 10**9 + other.nanosec != ns
                ):
                    raise ValueError("Track time or frame mismatch")
                p = d.bbox.center.position
                tracks[d.id].append(((ns - first) * 1e-9, p.x, p.y))
            previous = ns
            n += 1
    return {k: np.asarray(v) for k, v in tracks.items()}, n


def batch(tracks, interval, exclusions):
    samples = []
    ids = set()
    for track, table in sorted(tracks.items()):
        if track in exclusions:
            continue
        bounds = (table[:, 0] >= interval[0]) & (table[:, 0] < interval[1])
        rows = table[bounds]
        if len(rows) < 9:
            continue
        if not np.isfinite(rows).all() or np.any(np.diff(rows[:, 0]) <= 0):
            raise ValueError("Invalid trajectory")
        for clip in np.split(rows, np.flatnonzero(np.diff(rows[:, 0]) > 0.16) + 1):
            times = clip[:, 0]
            ready = times[0] + 1
            for anchor in times:
                if anchor < ready or anchor + 1.2 > times[-1]:
                    continue
                targets = anchor + np.r_[PAST, LEADS]
                right = np.minimum(len(times) - 1, np.searchsorted(times, targets))
                left = np.maximum(right - 1, 0)
                idx = np.where(
                    abs(times[left] - targets) < abs(times[right] - targets), left, right
                )
                if abs(times[idx] - targets).max() > 0.035:
                    continue
                if times[idx[5]] != anchor or times[idx[:6]].max() > anchor:
                    raise ValueError("Noncausal history")
                samples.append(clip[idx, 1:])
                ids.add(track)
                ready = anchor + 0.4
    if not samples:
        raise ValueError("No disjoint tracks in requested interval")
    x = np.stack(samples)
    return x[:, :6], x[:, 6:], ids


def candidates(history):
    t = PAST - PAST.mean()
    slope = np.einsum("ntd,t->nd", history, t) / (t @ t)
    recent = (history[:, -1] - history[:, -3]) / 0.4
    now = history[:, -1:]
    return {
        "persistence": np.repeat(now, 3, axis=1),
        "constant_velocity": now + slope[:, None] * LEADS[None, :, None],
        "recent_velocity": now + recent[:, None] * LEADS[None, :, None],
    }


def features(history):
    # Share one coefficient vector across planar axes. The features remain
    # equivariant to rotations and translations of the local sensor frame.
    delta = np.diff(history, axis=1)
    speed = np.linalg.norm(delta, axis=2).mean(axis=1, keepdims=True) / 0.2
    ratio = np.clip(speed / 10, 0, 2)[..., None]
    return np.concatenate([delta, delta * ratio, delta / (1 + ratio * 10)], axis=1)


def fit(history, future, penalty):
    a = features(history).transpose(0, 2, 1).reshape(-1, 15)
    b = (future - history[:, -1:]).transpose(0, 2, 1).reshape(-1, 3)
    return np.linalg.solve(a.T @ a + penalty * np.eye(a.shape[1]), a.T @ b)


def predict(history, model):
    return history[:, -1:] + np.einsum("nkd,kh->nhd", features(history), model)


def errors(pred, y):
    err = np.linalg.norm(pred - y, axis=2)
    return {
        "mean_m": err.mean(0).tolist(),
        "median_m": np.median(err, 0).tolist(),
        "ade_m": float(err.mean()),
        "p90_m": np.percentile(err, 90, axis=0).tolist(),
    }


def run(file, out):
    tracks, n = read(file)
    x, y, train_ids = batch(tracks, SPLITS["train"], set())
    v, w, valid_ids = batch(tracks, SPLITS["validation"], train_ids)
    validation = {}
    for reg in (0.01, 0.1, 1.0, 10.0, 100.0, 1000.0):
        model = fit(x, y, reg)
        validation[reg] = errors(predict(v, model), w)["ade_m"]
    best = min(validation, key=validation.get)
    model = fit(x, y, best)
    report = {
        "frames": n,
        "source_sha256": hashlib.sha256(file.read_bytes()).hexdigest(),
        "intervals_s": SPLITS,
        "horizons_s": LEADS.tolist(),
        "validation_ade_by_penalty": validation,
        "penalty": best,
        "coordinate_frame": "future lidar_cc",
        "reference": "tracked centres",
        "train_windows": len(x),
        "validation_windows": len(v),
        "train_ids": len(train_ids),
        "validation_ids": len(valid_ids),
    }
    # Freeze the learned coefficients and operating point before making test windows.
    out.mkdir(exist_ok=True, parents=True)
    np.savez_compressed(out / "relative.npz", coefficients=model)
    history, truth, test_ids = batch(tracks, SPLITS["test"], train_ids | valid_ids)
    report.update(
        test_windows=len(history),
        test_ids=len(test_ids),
        overlap=len((train_ids | valid_ids) & test_ids),
    )
    preds = candidates(history)
    preds["regularized"] = predict(history, model)
    report["test"] = {k: errors(p, truth) for k, p in preds.items()}
    (out / "tracks.json").write_text(json.dumps(report, indent=2, allow_nan=False))
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file", type=Path)
    parser.add_argument("out", type=Path)
    print(json.dumps(run(**vars(parser.parse_args())), indent=2))
