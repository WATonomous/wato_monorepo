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
"""LiDAR-only shadow forecast of future visible obstacle cells on scripted drives."""

import argparse
import json
import math
from collections import deque
from dataclasses import replace
from pathlib import Path

import numpy as np
import torch
from torch import nn

from .scenario import Scenario
from .sensing import HEIGHT, Lidar, rotation
from .types import Pose, Scan

CELL = 0.5
ROWS, COLS = 36, 72
HALF_WIDTH = ROWS * CELL / 2
DT_NS = 200_000_000
GRID = np.stack(
    np.meshgrid((np.arange(COLS) + 0.5) * CELL, (np.arange(ROWS) + 0.5) * CELL - HALF_WIDTH),
    axis=-1,
)
Observation = tuple[Scan, Pose]


def _beam(x, y):
    """Bucket azimuths at the simulated scanner's half-degree resolution."""
    return np.rint(np.arctan2(y, x) * (360 / math.pi)).astype(int) % 720


def lidar_bev(scan: Scan, pose: Pose, anchor: Pose) -> np.ndarray:
    """Return (obstacle hits, observed mask) in the current estimated ego frame."""
    pts = scan.points
    x, y, z = pts[:, :3].T
    hit = z + HEIGHT > 0.18
    angle, distance = _beam(x, y), np.hypot(x, y)
    # Conservative horizontal ray carving. A more distant ground return cannot
    # clear space behind an obstacle in the same azimuth bin.
    reach = np.zeros(720)
    np.maximum.at(reach, angle, distance)
    np.minimum.at(reach, angle[hit], distance[hit])
    origin = np.array([pose.x - anchor.x, pose.y - anchor.y]) @ rotation(anchor.yaw)
    rot = rotation(pose.yaw - anchor.yaw)
    gx, gy = np.moveaxis((GRID - origin) @ rot, -1, 0)
    visible = np.hypot(gx, gy) <= reach[_beam(gx, gy)]
    hits = np.zeros_like(visible)
    local = pts[hit, :2] @ rot.T + origin
    col, row = np.floor((local + [0, HALF_WIDTH]) / CELL).astype(int).T
    valid = (col >= 0) & (col < COLS) & (row >= 0) & (row < ROWS)
    hits[row[valid], col[valid]] = True
    return np.stack([hits, visible | hits]).astype(np.float32)


def _features(history):
    anchor = history[-1][1]
    return np.concatenate([lidar_bev(scan, pose, anchor) for scan, pose in history])


def _drive(index: int) -> list[Observation]:
    """A sensor log. Actors exist only on the rendering side of this boundary."""
    seed = 9000 + index
    rng = np.random.default_rng(seed)
    scene = Scenario.load("crossing", seed=seed, actor_shift=rng.uniform(-0.95, 0.35))
    sensor = Lidar(seed)
    speed = rng.uniform(5.0, 7.5)
    mirror = (-1, 1)[index % 2]
    actors = []
    for actor in scene.actors:
        p = actor.body.pose
        if actor.body.kind == "cyclist":
            p = replace(p, speed=rng.uniform(1.5, 2.6), x=p.x + rng.uniform(-1.5, 1.5))
        elif (index // 2) % 2:
            continue  # half of the drives have no parked van
        p = replace(p, y=mirror * p.y, yaw=mirror * p.yaw)
        actors.append(replace(actor, body=replace(actor.body, pose=p)))
    log = []
    for tick in range(23):
        stamp = tick * DT_NS
        t = stamp / 1e9
        if speed * t > 26:  # stop before the crossing
            break
        pose = replace(scene.ego, x=scene.ego.x + speed * t, speed=speed)
        scan = sensor.capture(pose, [a.at(t) for a in actors], stamp)
        log.append((scan, pose))
    return log


def _dataset(indices):
    x, y = [], []
    for i in indices:
        log = _drive(i)
        for j in range(2, len(log) - 2):
            x.append(_features(log[j - 2 : j + 1]))
            future_scan, future_pose = log[j + 2]
            y.append(lidar_bev(future_scan, future_pose, log[j][1]))
    return torch.from_numpy(np.stack(x)), torch.from_numpy(np.stack(y))


class _Forecast(nn.Module):
    """Learn local corrections to a prior that keeps the latest visible hits."""

    def __init__(self):
        super().__init__()
        self.cnn = nn.Sequential(
            nn.Conv2d(6, 12, 3, padding=1),
            nn.ReLU(),
            nn.Conv2d(12, 12, 3, padding=2, dilation=2),
            nn.ReLU(),
            nn.Conv2d(12, 12, 3, padding=1),
            nn.ReLU(),
            nn.Conv2d(12, 1, 1),
        )

    def forward(self, x):
        return self.cnn(x)[:, 0] + 5 * (x[:, -2] - 0.5)


class ShadowForecast:
    """Feed raw scans and capture-time pose estimates. No control output."""

    def __init__(self, path, device="cpu"):
        self._model = _Forecast()
        self._model.load_state_dict(torch.load(path, map_location="cpu", weights_only=True))
        self._model.to(device).eval()
        self.device = device
        self._log = deque()

    @torch.inference_mode()
    def update(self, scan: Scan, pose: Pose) -> np.ndarray | None:
        t = scan.time_ns
        if self._log and t <= self._log[-1][0].time_ns:
            self._log.clear()
        self._log.append((scan, pose))
        while self._log[0][0].time_ns < t - 2 * DT_NS - 1:
            self._log.popleft()
        history = []
        for delta in (2 * DT_NS, DT_NS, 0):
            obs = next((obs for obs in self._log if abs(obs[0].time_ns - (t - delta)) <= 1), None)
            if obs is None:
                return None
            history.append(obs)
        x = torch.from_numpy(_features(history)[None]).to(self.device)
        return self._model(x)[0].sigmoid().cpu().numpy()


def _score(pred, target):
    truth = target[:, 0].bool()
    observed = target[:, 1].bool()
    tp = int((pred & truth & observed).sum())
    fp = int((pred & ~truth & observed).sum())
    fn = int((~pred & truth & observed).sum())
    return {"iou": tp / max(1, tp + fp + fn), "tp": tp, "fp": fp, "fn": fn}


def train(out: Path, *, epochs=15, device="cpu", seed=37):
    if epochs < 1:
        raise ValueError("epochs must be positive")
    if device == "cuda" and not torch.cuda.is_available():
        raise RuntimeError("CUDA unavailable. Use --device cpu or install a CUDA build of torch.")
    torch.manual_seed(seed)
    train_ids, test_ids = list(range(12)), list(range(12, 16))
    x, y = (a.to(device) for a in _dataset(train_ids))
    test_x, test_y = (a.to(device) for a in _dataset(test_ids))
    model = _Forecast().to(device)
    optimizer = torch.optim.Adam(model.parameters(), lr=0.006)
    loss_fn = nn.BCEWithLogitsLoss(reduction="none", pos_weight=torch.tensor(4.0, device=device))
    losses = []
    for _ in range(epochs):
        total = torch.zeros((), device=device)
        for batch in torch.randperm(len(x), device=device).split(16):
            mask = y[batch, 1]
            error = loss_fn(model(x[batch]), y[batch, 0]) * mask
            loss = error.sum() / mask.sum().clamp_min(1)
            optimizer.zero_grad(set_to_none=True)
            loss.backward()
            optimizer.step()
            total += error.detach().sum()
        losses.append(float(total / y[:, 1].sum()))
    model.eval()
    with torch.inference_mode():
        pred = model(test_x) >= 0
        metrics = {
            "target": "future_visible_lidar_obstacle_returns",
            "horizon_s": 0.4,
            "grid": {
                "rows": ROWS,
                "cols": COLS,
                "resolution_m": CELL,
                "origin_xy_m": [0, -HALF_WIDTH],
            },
            "device": device,
            "seed": seed,
            "epochs": epochs,
            "training_loss": losses,
            "train_drives": train_ids,
            "test_drives": test_ids,
            "train_windows": len(x),
            "test_windows": len(test_x),
            "observed_test_cells": int(test_y[:, 1].sum()),
            "model": _score(pred, test_y),
            "persistence": _score(test_x[:, -2].bool(), test_y),
        }
    out.mkdir(exist_ok=True, parents=True)
    torch.save(model.cpu().state_dict(), out / "forecast.pt")
    (out / "metrics.json").write_text(
        json.dumps(metrics, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    return metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("runs/forecast"))
    parser.add_argument("--device", choices=["cpu", "cuda"], default="cpu")
    parser.add_argument("--epochs", type=int, default=15)
    args = parser.parse_args()
    if args.device == "cpu":
        torch.set_num_threads(min(torch.get_num_threads(), 4))
    print(json.dumps(train(args.out, device=args.device, epochs=args.epochs), indent=2))


if __name__ == "__main__":
    main()
