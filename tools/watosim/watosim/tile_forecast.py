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
"""LiDAR occupancy forecasting for the local road tile, independent of vehicle control.

The NumPy runtime consumes only measured returns, local ground residuals and
capture poses. PyTorch is imported only by the optional weight exporter.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .sensing import rotation
from .types import Pose, Scan

CELL = 0.5
ROWS, COLS = 36, 72
HALF_WIDTH = ROWS * CELL / 2
HORIZON_NS = 400_000_000
HORIZON = HORIZON_NS / 1e9
THRESHOLD = 0.5
GRID = np.stack(
    np.meshgrid((np.arange(COLS) + 0.5) * CELL, (np.arange(ROWS) + 0.5) * CELL - HALF_WIDTH),
    axis=-1,
)
# Names and shapes match the four convolutions in forecast._Forecast.
_SHAPES = {}
for _i, _shape in enumerate(((12, 6, 3, 3), (12, 12, 3, 3), (12, 12, 3, 3), (1, 12, 1, 1))):
    _SHAPES[f"cnn.{2 * _i}.weight"] = _shape
    _SHAPES[f"cnn.{2 * _i}.bias"] = (_shape[0],)


def _validate(weights):
    if set(weights) != set(_SHAPES):
        raise ValueError("Unexpected forecast model keys")
    for key, shape in _SHAPES.items():
        a = weights[key]
        if a.shape != shape or a.dtype != np.float32 or not np.isfinite(a).all():
            raise ValueError(f"Invalid forecast parameter {key}")


def export(checkpoint, destination):
    """One-time conversion of the bundled model to plain float32 arrays."""
    import torch

    params = torch.load(checkpoint, map_location="cpu", weights_only=True)
    weights = {key: tensor.detach().numpy() for key, tensor in params.items()}
    _validate(weights)
    np.savez_compressed(destination, **weights)


def _infer(features, weights):
    # Cross-correlate via an OIHW matrix and a zero-padded sliding window.
    x = features
    for i, dilation in ((0, 1), (2, 2), (4, 1), (6, 0)):
        kernel = weights[f"cnn.{i}.weight"]
        bias = weights[f"cnn.{i}.bias"]
        if dilation:
            size = 1 + 2 * dilation
            padded = np.pad(x, ((0, 0), (dilation, dilation), (dilation, dilation)))
            windows = np.lib.stride_tricks.sliding_window_view(padded, (size, size), axis=(1, 2))
            x = windows[..., ::dilation, ::dilation].transpose(0, 3, 4, 1, 2)
        x = kernel.reshape(len(bias), -1) @ x.reshape(-1, ROWS * COLS)
        x += bias[:, None]
        x = x.reshape(-1, ROWS, COLS)
        if dilation:
            np.maximum(x, 0, out=x)
    logits = x[0] + 5 * (features[-2] - 0.5)
    return 1 / (1 + np.exp(np.clip(-logits, -80, 80)))


def _beam(x, y):
    return np.rint(np.arctan2(y, x) * (360 / math.pi)).astype(int) % 720


@dataclass(frozen=True)
class _Capture:
    time_ns: int
    pose: Pose
    xy: np.ndarray
    reach: np.ndarray

    def align(self, anchor):
        """Reproject hits and ray visibility into the prediction-time ego frame."""
        origin = np.array([self.pose.x - anchor.x, self.pose.y - anchor.y]) @ rotation(anchor.yaw)
        relative = rotation(self.pose.yaw - anchor.yaw)
        gx, gy = np.moveaxis((GRID - origin) @ relative, -1, 0)
        limit = self.reach[_beam(gx, gy)]
        seen = (limit > 0) & (np.hypot(gx, gy) <= limit)
        occupied = np.zeros_like(seen)
        points = self.xy @ relative.T + origin
        col, row = np.floor((points + [0, HALF_WIDTH]) / CELL).astype(int).T
        valid = (col >= 0) & (col < COLS) & (row >= 0) & (row < ROWS)
        occupied[row[valid], col[valid]] = True
        return occupied, seen | occupied


def _capture(scan: Scan, pose: Pose, heights) -> _Capture:
    points = np.asarray(scan.points)
    h = np.asarray(heights)
    if points.ndim != 2 or points.shape[1] < 3 or h.shape != (len(points),):
        raise ValueError("Expected one ground residual per XYZ return")
    if not np.isfinite([pose.x, pose.y, pose.yaw]).all():
        raise ValueError("Non-finite capture pose")
    valid = np.isfinite(points[:, :3]).all(axis=1)
    xy = points[valid, :2]
    heights = h[valid]
    known = np.isfinite(heights)
    hit = known & (heights > 0.18)
    x, y = xy.T
    beams = _beam(x, y)
    distance = np.hypot(x, y)
    reach = np.zeros(720)
    np.maximum.at(reach, beams[known], distance[known])
    np.minimum.at(reach, beams[hit], distance[hit])
    # Leave the cell containing an unclassified endpoint unknown, even when a
    # farther ground return in the same horizontal beam would clear it.
    np.minimum.at(reach, beams[~known], distance[~known] - CELL / math.sqrt(2))
    return _Capture(scan.time_ns, pose, xy[hit], reach)


@dataclass(frozen=True)
class Prediction:
    """Uncapped score grid and current observations, indexed by [row, column]."""

    time_ns: int
    pose: Pose
    scores: np.ndarray
    hits: np.ndarray
    visible: np.ndarray

    def world_xy(self):
        return GRID @ rotation(self.pose.yaw).T + [self.pose.x, self.pose.y]

    def _candidates(self):
        keep = self.scores >= THRESHOLD
        return self.world_xy()[keep], self.scores[keep]

    def overlay(self):
        points, scores = self._candidates()
        # Give the road ahead priority over dense clusters at the roadside.
        lateral = GRID[..., 1][self.scores >= THRESHOLD]
        order = np.lexsort((-scores, np.abs(lateral) > 3.5))[:128]
        cells = np.column_stack((points[order], scores[order])).round(4).tolist()
        return {"time_ns": int(self.time_ns), "horizon": HORIZON, "cells": cells}

    def path_distance(self, path):
        """Advisory longitudinal range in metres from the start of an increasing-X path."""
        path = np.asarray(path)
        if len(path) < 2:
            return None
        points, _ = self._candidates()
        x, y = points.T
        offset = y - np.interp(x, path[:, 0], path[:, 1])
        keep = (x > path[0, 0] + 1.8) & (x < path[-1, 0]) & (np.abs(offset) < 1.1)
        return float(x[keep].min() - path[0, 0]) if keep.any() else None


class TileForecast:
    """One causal stream per vehicle. Warm up with 400 ms of scan history."""

    def __init__(self, tile: Path):
        with np.load(Path(tile) / "forecast.npz", allow_pickle=False) as data:
            self._weights = dict(data)
        _validate(self._weights)
        self._history = deque()
        self.latest: Prediction | None = None

    def update(self, scan: Scan, pose: Pose, heights):
        current = _capture(scan, pose, heights)
        t = current.time_ns
        self.latest = None
        if self._history and t <= self._history[-1].time_ns:
            self._history.clear()
        self._history.append(current)
        while self._history[0].time_ns < t - HORIZON_NS - 1:
            self._history.popleft()
        channels = []
        for delta in (HORIZON_NS, HORIZON_NS // 2, 0):
            frame = next((c for c in self._history if abs(c.time_ns - (t - delta)) <= 1), None)
            if frame is None:
                return None
            hits, visible = frame.align(pose)
            if not visible.any():
                return None
            channels.extend((hits, visible))
        scores = _infer(np.asarray(channels, dtype=np.float32), self._weights)
        self.latest = Prediction(t, pose, scores, hits, visible)
        return self.latest.overlay()


@dataclass
class _Counts:
    cells: int = 0
    tp: int = 0
    fp: int = 0
    fn: int = 0
    squared: float = 0.0

    def add(self, scores, truth, mask):
        y = truth[mask]
        p = scores[mask].astype(np.float64)
        hit = p >= THRESHOLD
        self.cells += len(y)
        self.tp += int(np.count_nonzero(hit & y))
        self.fp += int(np.count_nonzero(hit & ~y))
        self.fn += int(np.count_nonzero(~hit & y))
        self.squared += float(np.square(p - y).sum())

    def report(self):
        union = self.tp + self.fp + self.fn
        return {
            "tp": self.tp,
            "fp": self.fp,
            "fn": self.fn,
            "iou": self.tp / union if union else None,
            "f1": 2 * self.tp / (union + self.tp) if union else None,
            "brier": self.squared / self.cells if self.cells else None,
        }


def _moving_mask(prediction, actors):
    """Evaluation only. Allow a cell of margin for quantization at actor edges."""
    xy = prediction.world_xy()
    mask = np.zeros((ROWS, COLS), dtype=bool)
    for actor in actors:
        if math.hypot(actor["vx"], actor["vy"]) <= 0.05:
            continue
        local = (xy - [actor["x"], actor["y"]]) @ rotation(actor["yaw"])
        mask |= (np.abs(local[..., 0]) <= actor["length"] / 2 + CELL) & (
            np.abs(local[..., 1]) <= actor["width"] / 2 + CELL
        )
    return mask


class ForecastMetrics:
    """Pool visible future cells from paired scans without retaining past recordings."""

    def __init__(self):
        self.windows = 0
        self._groups = {k: (_Counts(), _Counts()) for k in ("all", "moving", "static")}

    def update(self, prediction, scan, pose, heights, moving=()):
        if prediction is None or abs(scan.time_ns - prediction.time_ns - HORIZON_NS) > 1:
            return False
        truth, seen = _capture(scan, pose, heights).align(prediction.pose)
        if not seen.any():
            return False
        dynamic = _moving_mask(prediction, moving)
        for key, mask in (("all", seen), ("moving", seen & dynamic), ("static", seen & ~dynamic)):
            model, baseline = self._groups[key]
            model.add(prediction.scores, truth, mask)
            baseline.add(prediction.hits, truth, mask)
        self.windows += 1
        return True

    def report(self):
        data = {"horizon": HORIZON, "threshold": THRESHOLD, "windows": self.windows}
        for key, (model, baseline) in self._groups.items():
            data[key] = {
                "cells": model.cells,
                "occupied": model.tp + model.fn,
                "model": model.report(),
                "persistence": baseline.report(),
            }
        return data


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(
        description="Export a trained occupancy model for the tile runtime"
    )
    parser.add_argument("checkpoint", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    export(args.checkpoint, args.destination)
