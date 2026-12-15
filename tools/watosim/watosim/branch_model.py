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
"""Learn ego-relative future LiDAR hits under alternative Ackermann commands."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F

from .branch_data import CELL, CHANNELS, HEIGHT_CELLS, HORIZONS, POLICIES, WIDTH, features, rollouts


def grids(moves):
    """Project target cell centres back into the past ego frame for each action and horizon."""
    x, y, theta = moves[..., :3].flatten(0, 1).unsqueeze(-1).unsqueeze(-1).unbind(1)
    dx = (torch.arange(WIDTH, device=x.device)[None, None, :] + 0.5) * CELL
    dy = (
        torch.arange(HEIGHT_CELLS, device=x.device)[None, :, None] + 0.5 - HEIGHT_CELLS / 2
    ) * CELL
    c, s = theta.cos(), theta.sin()
    return torch.stack(
        (
            (x + c * dx - s * dy) * (2 / (WIDTH * CELL)) - 1,
            (y + s * dx + c * dy) * (2 / (HEIGHT_CELLS * CELL)),
        ),
        -1,
    )


def warp(inputs, grid):
    return F.grid_sample(inputs.repeat_interleave(len(HORIZONS), dim=0), grid, align_corners=False)


class ActionForecast(nn.Module):
    """Predict three vertical hit bands at three horizons in each future body frame."""

    def __init__(self):
        super().__init__()
        self.history = nn.Sequential(
            nn.Conv2d(3 * CHANNELS, 24, 3, padding=1),
            nn.SiLU(),
            nn.Conv2d(24, 24, 3, padding=2, dilation=2),
            nn.SiLU(),
            nn.Conv2d(24, 16, 3, padding=1),
            nn.SiLU(),
        )
        self.controls = nn.Sequential(nn.Linear(7, 16), nn.SiLU(), nn.Linear(16, 32))
        self.readout = nn.Sequential(
            nn.Conv2d(16, 16, 3, padding=1), nn.SiLU(), nn.Conv2d(16, 3, 1)
        )

    def forward(self, obs, moves):
        grid = grids(moves)
        aligned = warp(self.history(obs), grid)
        # The commanded speed and steering affect both the camera transform
        # and the learned channel gains. There are no future observations here.
        t = moves.new_tensor(HORIZONS)[None, :, None].expand(len(obs), -1, -1)
        ctrl = torch.cat((moves / moves.new_tensor([10, 4, 0.5, 10, 10, 0.2]), t), dim=2).flatten(
            0, 1
        )
        gain, bias = self.controls(ctrl).chunk(2, dim=1)
        aligned = aligned * (1 + gain[:, :, None, None]) + bias[:, :, None, None]
        reference = warp(obs[:, -CHANNELS : -CHANNELS + 3], grid)
        pred = self.readout(aligned) + 4.0 * reference - 2.0
        return (
            pred.reshape(len(obs), len(HORIZONS), 3, HEIGHT_CELLS, WIDTH),
            reference.reshape(len(obs), len(HORIZONS), 3, HEIGHT_CELLS, WIDTH),
        )


def forecast(net, packets, calibration, steering=0.0, commands=None):
    x = features(packets, calibration)
    u = rollouts(packets[-1][1].speed, steering, commands)
    device = next(net.parameters()).device
    with torch.inference_mode():
        obs = torch.as_tensor(x, device=device).unsqueeze(0).expand(len(u), -1, -1, -1)
        scores = net(obs, torch.as_tensor(u, device=device))[0].sigmoid()
    return scores.cpu().numpy(), u


def save(net, path):
    np.savez_compressed(path, **{k: v.detach().cpu().numpy() for k, v in net.state_dict().items()})


def load(path):
    net = ActionForecast()
    with np.load(path, allow_pickle=False) as data:
        net.load_state_dict({k: torch.from_numpy(data[k]) for k in data.files})
    return net.eval()


def scores(p, y):
    tp = ((p >= 0.5) & (y > 0)).sum((0, 2, 3, 4))
    n = (p >= 0.5).sum((0, 2, 3, 4))
    total = (y > 0).sum((0, 2, 3, 4))
    return {
        "f1": (2 * tp / (n + total).clamp_min(1)).tolist(),
        "iou": (tp / (n + total - tp).clamp_min(1)).tolist(),
        "brier": ((p - y) ** 2).mean((0, 2, 3, 4)).tolist(),
    }


def train(file, out, epochs=14, device="cpu", seed=41):
    torch.manual_seed(seed)
    torch.set_num_threads(3)
    with np.load(file, allow_pickle=False) as d:
        x, u, y = (
            torch.as_tensor(d[name], device=device, dtype=torch.float32) for name in ("x", "u", "y")
        )
        seeds = d["seeds"].tolist()
    n = int(len(x) * 0.85)
    if n < 4 or len(set(seeds)) != len(x) or epochs < 1:
        raise ValueError("Need distinct training and test episodes")
    net = ActionForecast().to(device)
    optim = torch.optim.AdamW(net.parameters(), lr=0.003)
    losses = []
    for epoch in range(epochs):
        total = 0.0
        for rows in torch.randperm(n * 4, device=device).split(32):
            i, j = rows // 4, rows % 4
            pred, _ = net(x[i], u[i, j])
            truth = y[i, j]
            loss = F.binary_cross_entropy_with_logits(pred, truth, pos_weight=pred.new_tensor(2.4))
            optim.zero_grad(set_to_none=True)
            loss.backward()
            optim.step()
            total += float(loss.detach()) * len(rows)
        losses.append(total / (n * 4))
        print(epoch + 1, losses[-1], flush=True)
    out = Path(out)
    out.mkdir(exist_ok=True, parents=True)
    save(net, out / "action.npz")
    net.eval()
    report = {
        "horizons_s": HORIZONS,
        "actions": POLICIES,
        "seed": seed,
        "train_seeds": [seeds[0], seeds[n - 1]],
        "test_seeds": [seeds[n], seeds[-1]],
        "train_episodes": n,
        "test_episodes": len(x) - n,
        "train_branches": n * 4,
        "test_branches": (len(x) - n) * 4,
        "parameters": sum(p.numel() for p in net.parameters()),
        "loss": losses,
        "device": device,
    }
    with torch.inference_mode():
        y = y[n:].flatten(0, 1)
        test = u[n:].flatten(0, 1)
        base = x[n:].repeat_interleave(4, dim=0)
        for name in ("model", "no_rgb", "no_radar", "no_lidar", "always_maintain"):
            obs = base.clone()
            branch = test
            if name == "always_maintain":
                branch = u[n:, 0].repeat_interleave(4, dim=0)
            if name in ("no_rgb", "no_radar", "no_lidar"):
                a, b = {"no_rgb": (3, 7), "no_radar": (7, 9), "no_lidar": (0, 3)}[name]
                obs.view(len(obs), 3, CHANNELS, HEIGHT_CELLS, WIDTH)[:, :, a:b] = 0
            probs, baseline = zip(
                *(net(xb, ub) for xb, ub in zip(obs.split(24), branch.split(24), strict=True)),
                strict=True,
            )
            report[name] = scores(torch.cat(probs).sigmoid(), y)
            if name == "model":
                report["rigid_persistence"] = scores(torch.cat(baseline), y)
    (out / "metrics.json").write_text(json.dumps(report, indent=2, allow_nan=False))
    return report


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--epochs", type=int, default=14)
    parser.add_argument("--device", default="cpu")
    print(train(**vars(parser.parse_args())))
