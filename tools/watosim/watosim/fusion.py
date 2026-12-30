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
"""Small tri-modal voxel forecaster. Training targets come from later range scans."""

from __future__ import annotations

import argparse
import json
from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F

from .radar import Radar
from .render import CameraRig
from .scenario import Scenario
from .sensing import HEIGHT, Lidar, rotation
from .types import Pose, Scan

SIZE = np.array([0.5, 0.5, 0.8])
ORIGIN = np.array([0.0, -9.0, 0.18])
SHAPE = (3, 36, 72)  # height, lateral, forward
DT_NS = 200_000_000
HORIZONS = (0.2, 0.4)
N_CHANNELS = 8


@dataclass(frozen=True)
class Packet:
    scan: Scan
    pose: Pose
    image: np.ndarray
    radar: np.ndarray


def _indices(xyz):
    voxel = np.floor((xyz - ORIGIN) / SIZE).astype(int)
    mask = ((voxel >= 0) & (voxel < SHAPE[::-1])).all(axis=1)
    return mask, tuple(voxel[mask, ::-1].T)


def _align(xyz, pose, anchor):
    translation = np.array([pose.x - anchor.x, pose.y - anchor.y]) @ rotation(anchor.yaw)
    result = xyz.copy()
    result[:, :2] = xyz[:, :2] @ rotation(pose.yaw - anchor.yaw).T + translation
    return result


def _geometry(scan, pose, anchor):
    rays = scan.points[:, :3].astype(float)
    source = np.array([[0.0, 0.0, HEIGHT]])
    points = _align(rays + source, pose, anchor)
    origin = _align(source, pose, anchor)
    hits = np.zeros(SHAPE, np.float32)
    observed = np.zeros_like(hits)
    keep, indices = _indices(points)
    hits[indices] = 1
    # Only mark free space along measured rays. Sparse subsampling can leave
    # unknowns, so neither unobserved sectors nor occluded cells are negatives.
    rays = points - origin
    lengths = np.linalg.norm(rays, axis=1)
    select = (rays[:, 0] > 0) & (lengths > 0.4)
    directions = rays[select] / lengths[select, None]
    distances = np.arange(0.3, 38.0, 0.4)
    row, col = np.nonzero(distances[None, :] < lengths[select, None])
    _, free = _indices(origin + directions[row] * distances[col, None])
    observed[free] = 1
    observed[indices] = 1
    return hits, observed, keep, indices


def encode(packet: Packet, anchor: Pose, calibration):
    """[hit, observed, R, G, B, color-valid, radar, compensated Doppler]."""
    hits, obs, valid, where = _geometry(packet.scan, packet.pose, anchor)
    volume = np.zeros((N_CHANNELS, *SHAPE), np.float32)
    volume[0] = hits
    volume[1] = obs
    xyz = packet.scan.points[valid, :3] + [0.0, 0.0, HEIGHT]
    transform = np.asarray(calibration["T_body_from_camera"])
    camera = (xyz - transform[:3, 3]) @ transform[:3, :3]
    uvw = camera @ np.asarray(calibration["K"]).T
    uv = np.rint(uvw[:, :2] / np.maximum(uvw[:, 2:], 1e-6)).astype(np.int64)
    h, w = packet.image.shape[:2]
    if (w, h) != (calibration["width"], calibration["height"]):
        raise ValueError("Image dimensions disagree with the calibration")
    project = (uvw[:, 2] > 0.1) & ((uv >= 0) & (uv < [w, h])).all(axis=1)
    pixels = packet.image[uv[project, 1], uv[project, 0]].astype(np.float32) / 255.0
    idx = tuple(axis[project] for axis in where)
    np.add.at(volume[5], idx, 1)
    for i in range(3):
        np.add.at(volume[i + 2], idx, pixels[:, i])
    volume[2:5] /= np.maximum(1, volume[5])
    volume[5] = volume[5] > 0

    radar = packet.radar
    active, idx = _indices(_align(radar[:, :3], packet.pose, anchor))
    vector = radar[active, :2] - [1.9, 0.0]
    doppler = radar[active, 3] + packet.pose.speed * vector[:, 0] / np.maximum(
        0.01, np.linalg.norm(vector, axis=1)
    )
    np.add.at(volume[6], idx, 1)
    np.add.at(volume[7], idx, doppler / 10.0)
    volume[7] /= np.maximum(1, volume[6])
    volume[6] = volume[6] > 0
    return volume


def features(past, calibration):
    if len(past) != 3 or any(
        b.scan.time_ns - a.scan.time_ns != DT_NS for a, b in zip(past[:-1], past[1:], strict=True)
    ):
        raise ValueError("Need three consecutive 5 Hz sensor packets")
    return np.concatenate([encode(p, past[-1].pose, calibration) for p in past])


def target(current, future):
    """Voxel hits and a conservative nearest-surface flow proxy in metres."""
    labels = np.zeros((6, *SHAPE), np.float32)
    labels[0], labels[1], _, _ = _geometry(future.scan, future.pose, current.pose)
    _, src = _indices(current.scan.points[:, :3] + [0, 0, HEIGHT])
    before = np.unique(np.stack(src, axis=1), axis=0)
    after = np.argwhere(labels[0] > 0)
    if len(before) and len(after):
        # Chunk the all-pairs search to bound memory on dense scans.
        for start in range(0, len(before), 128):
            rows = before[start : start + 128]
            delta = (after[None, :, ::-1] - rows[:, None, ::-1]) * SIZE
            d2 = np.sum(delta**2, axis=-1)
            nearest = d2.argmin(axis=1)
            keep = np.min(d2, axis=1) <= 1.5**2
            idx = tuple(rows[keep].T)
            labels[2][idx] = 1
            labels[3:][(slice(None), *idx)] = delta[np.arange(len(rows)), nearest][keep].T
    return labels


class VoxelForecast(nn.Module):
    def __init__(self):
        super().__init__()
        self.net = nn.Sequential(
            nn.Conv3d(3 * N_CHANNELS, 16, 3, padding=1),
            nn.SiLU(),
            nn.Conv3d(16, 16, (1, 3, 3), padding=(0, 2, 2), dilation=(1, 2, 2)),
            nn.SiLU(),
            nn.Conv3d(16, len(HORIZONS) * 4, 1),
        )

    def forward(self, x):
        out = self.net(x).reshape(len(x), len(HORIZONS), 4, *SHAPE)
        return out[:, :, 0] + 4 * (x[:, None, -N_CHANNELS] - 0.5), 1.5 * torch.tanh(out[:, :, 1:])


def _drive(index, calibration_rig):
    seed = 313 + index
    rng = np.random.default_rng(seed)
    s = Scenario.load("crossing", seed=seed, actor_shift=rng.uniform(-0.75, 0.4))
    lidar, radar = Lidar(seed), Radar(seed)
    actors = []
    mirror = (-1, 1)[index % 2]
    for a in s.actors:
        if a.body.kind == "van" and (index // 2) % 2:
            continue
        p = a.body.pose
        if p.speed:
            p = replace(p, speed=rng.uniform(1.4, 2.8), x=p.x + rng.uniform(-1.5, 1.5))
        body = replace(a.body, pose=replace(p, y=p.y * mirror, yaw=p.yaw * mirror))
        actors.append(replace(a, body=body))
    speed = rng.uniform(4.0, 6.5)
    log = []
    for i in range(20):
        t = i / 5
        pose = replace(s.ego, x=s.ego.x + t * speed, speed=speed)
        bodies = tuple(a.at(t) for a in actors)
        image = calibration_rig.capture(pose, bodies, s.route.points)["front"]
        stamp = i * DT_NS
        log.append(
            Packet(
                lidar.capture(pose, bodies, stamp), pose, image, radar.capture(pose, bodies, stamp)
            )
        )
    return log


def dataset(ids):
    rig = CameraRig(width=160, height=90)
    x, y = [], []
    for drive in ids:
        packets = _drive(drive, rig)
        for i in range(2, len(packets) - 2):
            x.append(features(packets[i - 2 : i + 1], rig.calibration()))
            y.append(np.stack([target(packets[i], packets[i + j]) for j in (1, 2)]))
    return torch.from_numpy(np.stack(x)), torch.from_numpy(np.stack(y))


def _score(prediction, flow, labels):
    metrics = []
    for i, horizon in enumerate(HORIZONS):
        pred = prediction[:, i] > 0
        hits = labels[:, i, 0].bool()
        observed = labels[:, i, 1].bool()
        valid = labels[:, i, 2].bool()
        residual = torch.linalg.vector_norm(flow[:, i] - labels[:, i, 3:], dim=1)
        moving = valid & (labels[:, i, 3:].abs().sum(dim=1) > 0)
        metrics.append(
            {
                "seconds": horizon,
                "iou": float((pred & hits).sum() / ((pred | hits) & observed).sum().clamp_min(1)),
                "correspondences": int(valid.sum()),
                "surface_epe_m": float(residual[valid].sum() / valid.sum().clamp_min(1)),
                "nonzero_correspondences": int(moving.sum()),
                "nonzero_epe_m": float(residual[moving].sum() / moving.sum().clamp_min(1)),
            }
        )
    return metrics


def train(out, epochs=10, device="cpu", seed=37):
    if epochs < 1:
        raise ValueError("Need positive epochs")
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    torch.manual_seed(seed)
    model = VoxelForecast().to(device)
    optimizer = torch.optim.AdamW(model.parameters(), lr=0.005)
    train_ids, test_ids = list(range(12)), list(range(12, 16))
    x, y = (t.to(device) for t in dataset(train_ids))
    losses = []
    for _ in range(epochs):
        losses_batch = []
        for ix in torch.randperm(len(x), device=device).split(12):
            labels = y[ix]
            logits, flow = model(x[ix])
            observed = labels[:, :, 1]
            costs = F.binary_cross_entropy_with_logits(
                logits, labels[:, :, 0], reduction="none", pos_weight=x.new_tensor(3.0)
            )
            loss = (costs * observed).sum() / observed.sum().clamp_min(1)
            valid = labels[:, :, 2]
            residual = F.smooth_l1_loss(flow, labels[:, :, 3:], reduction="none", beta=0.2).sum(2)
            loss = loss + 0.5 * (residual * valid).sum() / valid.sum().clamp_min(1)
            optimizer.zero_grad(set_to_none=True)
            loss.backward()
            optimizer.step()
            losses_batch.append(float(loss.detach()))
        losses.append(float(np.mean(losses_batch)))
    model.eval()
    torch.save(model.state_dict(), out / "fusion.pt")
    with torch.inference_mode():
        val, targets = (t.to(device) for t in dataset(test_ids))
        scores = {}
        for name, drop in [
            ("all", ()),
            ("no_rgb", (2, 3, 4, 5)),
            ("no_radar", (6, 7)),
            ("lidar_only", (2, 3, 4, 5, 6, 7)),
        ]:
            data = val.clone()
            if drop:
                data.reshape(len(val), 3, N_CHANNELS, *SHAPE)[:, :, list(drop)] = 0
            logits, flow = model(data)
            scores[name] = _score(logits, flow, targets)
        scores["persist"] = _score(
            val[:, None, -N_CHANNELS].expand_as(logits), torch.zeros_like(flow), targets
        )
    report = {
        "seed": seed,
        "epochs": epochs,
        "device": device,
        "train_drives": train_ids,
        "test_drives": test_ids,
        "train_windows": len(x),
        "test_windows": len(val),
        "loss": losses,
        "scores": scores,
        "flow_target": "nearest future LiDAR surface, no identities",
    }
    (out / "validation.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return report


class FusionObserver:
    """Collect synchronous RGB, radar and delivered scans, predict only in shadow."""

    def __init__(self, checkpoint, rig, seed, device="cpu"):
        self.model = VoxelForecast()
        self.model.load_state_dict(torch.load(checkpoint, map_location="cpu", weights_only=True))
        self.model.to(device).eval()
        self.device = device
        self.radar = Radar(seed)
        self.calibration = rig.calibration()
        self.pending = {}
        self.history = deque(maxlen=3)

    @torch.inference_mode()
    def update(self, frame, capture_pose):
        if frame.time_ns % DT_NS == 0 and "front" in frame.images:
            # Actor state is used only to simulate the radar sensor.
            radar = self.radar.capture(frame.ego, frame.bodies, frame.time_ns)
            self.pending[frame.time_ns] = (frame.images["front"], radar)
        if frame.scan is None:
            return {}
        ns = frame.scan.time_ns
        self.pending = {k: v for k, v in self.pending.items() if k >= ns}
        if ns not in self.pending:
            return {}
        image, radar = self.pending.pop(ns)
        if self.history and ns - self.history[-1].scan.time_ns != DT_NS:
            self.history.clear()
        self.history.append(Packet(frame.scan, capture_pose, image, radar))
        result = {"radar": radar}
        if len(self.history) == 3:
            x = features(list(self.history), self.calibration)
            logits, flow = self.model(torch.from_numpy(x[None]).to(self.device))
            result.update(
                occupancy_4d=logits[0].sigmoid().cpu().numpy(),
                flow_xyz=flow[0].cpu().numpy(),
                surface_mask=x[-N_CHANNELS].astype(bool),
                horizons_s=HORIZONS,
                voxel_size_xyz=SIZE,
                origin_xyz=ORIGIN,
            )
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--epochs", type=int, default=10)
    parser.add_argument("--device", choices=("cpu", "cuda"), default="cpu")
    args = parser.parse_args()
    torch.set_num_threads(min(torch.get_num_threads(), 4))
    print(json.dumps(train(**vars(args)), indent=2))


if __name__ == "__main__":
    main()
