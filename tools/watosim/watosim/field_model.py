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
"""Action-conditioned advisory occupancy and effective backward-flow fields."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F

from .branch_data import CELL, CHANNELS, HEIGHT_CELLS, HORIZONS, WIDTH
from .branch_model import ActionForecast, grids, scores, warp
from .branch_model import load as load_teacher


class FieldForecast(nn.Module):
    """Frozen synthetic prior, learned displacement and a local hit refinement head.

    All coordinates refer to the measured anchor, then the command rollout. Training
    supervision consists of future returns, without actor labels or flow vectors.
    """

    def __init__(self, teacher):
        super().__init__()
        self.prior = teacher.requires_grad_(False).eval()
        self.register_buffer("blend", torch.tensor([1.0, 0.0, 0.0, 0.5]))
        self.velocity = nn.Sequential(
            nn.Conv2d(CHANNELS * 3, 12, 3, padding=1),
            nn.SiLU(),
            nn.Conv2d(12, 12, 3, padding=2, dilation=2),
            nn.SiLU(),
            nn.Conv2d(12, 2, 1),
        )
        nn.init.zeros_(self.velocity[-1].weight)
        nn.init.zeros_(self.velocity[-1].bias)
        self.adjust = nn.Sequential(
            nn.Conv2d(20, 16, 3, padding=1),
            nn.SiLU(),
            nn.Conv2d(16, 12, 3, padding=1),
            nn.SiLU(),
            nn.Conv2d(12, 3, 1),
        )

    def fields(self, obs, moves):
        if obs.shape[1:] != (27, 36, 72) or moves.shape != (len(obs), 3, 6):
            raise ValueError("Expected three aligned sensor grids and three six-value poses")
        prior, reference = self.prior(obs, moves)
        grid = grids(moves)
        # Vector in the anchor axes, sampled at each future location. The residual is
        # bounded at +/- 10 m/s and trained only as an occupancy transport proxy.
        planar = warp(10 * torch.tanh(self.velocity(obs)), grid)
        dt = obs.new_tensor(HORIZONS).repeat(len(obs))[:, None, None, None]
        scale = obs.new_tensor([2 / (WIDTH * CELL), 2 / (HEIGHT_CELLS * CELL)])[None, :, None, None]
        lagged = warp(obs[:, -9:-6], grid - (dt * planar * scale).permute(0, 2, 3, 1))
        stack = warp(torch.cat((obs[:, :3], obs[:, 9:12], obs[:, -9:]), 1), grid)
        components = torch.cat(
            (
                stack,
                lagged,
                prior.flatten(0, 1).sigmoid().amax(1, keepdim=True),
                dt.expand(-1, -1, HEIGHT_CELLS, WIDTH),
            ),
            1,
        )
        delta = self.adjust(components).reshape_as(prior)
        # Keep fractional sub-cell evidence, including cells without a prior.
        logits = 0.4 * prior + 0.6 * (5 * reference - 2) + delta
        return logits, reference, planar.reshape(len(obs), 3, 2, 36, 72), lagged.reshape_as(prior)

    def experts(self, obs, moves):
        logits, reference, flow, _ = self.fields(obs, moves)
        # Preserve static boundaries from three scans in dense, measured scenes.
        pool = obs.reshape(len(obs), 3, 9, 36, 72)[:, :, :3].amax(1)
        history = warp(pool, grids(moves)).reshape_as(reference)
        old = self.prior(obs, moves)[0].sigmoid()
        return logits.sigmoid(), old, history, reference, flow

    def forward(self, obs, moves):
        neural, old, history, reference, flow = self.experts(obs, moves)
        self.last_flow = flow.detach()
        a, b, c, cut = self.blend
        mixed = neural * a + old * b + history * c
        return torch.logit(mixed, eps=1e-6) - torch.logit(cut), reference


def load(path, *, raw=False):
    model = FieldForecast(ActionForecast())
    with np.load(path, allow_pickle=False) as d:
        params = {k: torch.from_numpy(d[k]) for k in d.files}
    if raw and "blend" not in params:
        params["blend"] = model.blend
    if not all(torch.isfinite(w).all() for w in params.values()):
        raise ValueError("Non-finite field checkpoint")
    model.load_state_dict(params)
    blend = model.blend
    if (blend[:3] < 0).any() or abs(blend[:3].sum() - 1) > 1e-5 or not 0 < blend[3] < 1:
        raise ValueError("Invalid blend calibration")
    return model.eval()


def _tensors(d, keys):
    return tuple(torch.as_tensor(d[k], dtype=torch.float32) for k in keys)


def split_check(d):
    windows = []
    for key in ("train", "validation", "test"):
        ns = d[key + "_ns"]
        if (
            ns.ndim != 2
            or ns.shape[1] != 3
            or len(ns) < 8
            or np.any(np.diff(ns, axis=1) <= 0)
            or np.any(np.diff(ns[:, 1]) <= 0)
        ):
            raise ValueError("Non-monotonic source windows")
        low, high = int(ns[:, 0].min()), int(ns[:, 2].max())
        if any(low < b + 2_000_000_000 and high > a - 2_000_000_000 for a, b in windows):
            raise ValueError("Need a two-second guard between each source split")
        windows.append((low, high))


def eval_batches(net, x, u):
    with torch.inference_mode():
        outputs = [net.fields(a, b) for a, b in zip(x.split(16), u.split(16), strict=True)]
        p, r, velocity, lagged = (torch.cat(chunks) for chunks in zip(*outputs, strict=True))
    return p.sigmoid(), r, velocity, lagged


def train(private, synthetic, teacher, out, epochs=9, seed=711):
    """Select the epoch on a separate real validation interval only."""
    if not 1 <= epochs <= 200:
        raise ValueError("Invalid epoch count")
    torch.set_num_threads(2)
    torch.manual_seed(seed)
    teacher, out = Path(teacher), Path(out)
    with np.load(private, allow_pickle=False) as d:
        split_check(d)
        x, u, y = _tensors(d, ["train_x", "train_u", "train_y"])
        val = _tensors(d, ["validation_x", "validation_u", "validation_y"])
        meta = json.loads(str(d["metadata"]))
    with np.load(synthetic, allow_pickle=False) as d:
        if not np.array_equal(d["seeds"], np.arange(8710, 9094)):
            raise ValueError("Expected the original 384 distinct synthetic episodes")
        sx, su, sy = _tensors(d, ["x", "u", "y"])
    model = FieldForecast(load_teacher(teacher))
    trainable = [v for v in model.parameters() if v.requires_grad]
    optim = torch.optim.AdamW(trainable, lr=0.003)
    top = -1
    out.mkdir(exist_ok=True, parents=True)
    report = {
        "source": meta,
        "real_train_count": len(x),
        "synthetic_train_seeds": [8710, 9035],
        "seed": seed,
        "teacher_sha256": hashlib.sha256(teacher.read_bytes()).hexdigest(),
        "trainable_parameters": sum(v.numel() for v in trainable),
        "selection": "maximum mean validation F1 across three horizons at fixed threshold 0.5",
        "epochs": [],
    }
    for epoch in range(epochs):
        # Replay synthetic trajectories to retain counterfactual supervision during adaptation.
        i = torch.randperm(326)[: len(x)]
        j = torch.randint(0, 4, (len(i),))
        X, U, Y = torch.cat((x, sx[i])), torch.cat((u, su[i, j])), torch.cat((y, sy[i, j]))
        model.train()
        loss_total = 0
        for rows in torch.randperm(len(X)).split(16):
            logits, _, flow, shifted = model.fields(X[rows], U[rows])
            label = Y[rows]
            hit = F.binary_cross_entropy_with_logits(
                logits, label, pos_weight=logits.new_tensor(2.0)
            )
            # Soft transport loss rewards a displacement if hits arrive at future hit cells.
            transport = (shifted - label).square().mean()
            smooth = flow.diff(dim=-1).abs().mean() + flow.diff(dim=-2).abs().mean()
            loss = hit + 0.35 * transport + 0.00015 * smooth
            optim.zero_grad(set_to_none=True)
            loss.backward()
            optim.step()
            loss_total += loss.item() * len(rows)
        model.eval()
        p, r, *_ = eval_batches(model, val[0], val[1])
        f1 = scores(p, val[2])["f1"]
        report["epochs"].append(
            {"epoch": epoch + 1, "loss": loss_total / len(X), "validation_f1": f1}
        )
        print(epoch + 1, round(loss_total / len(X), 5), np.round(f1, 3), flush=True)
        if np.mean(f1) > top:
            top = np.mean(f1)
            report["selected_epoch"] = epoch + 1
            np.savez_compressed(
                out / "field.npz",
                **{
                    k: v.detach().cpu().numpy()
                    for k, v in model.state_dict().items()
                    if k != "blend"
                },
            )
    report["validation_rigid_f1"] = scores(r, val[2])["f1"]
    report["checkpoint_sha256"] = hashlib.sha256((out / "field.npz").read_bytes()).hexdigest()
    (out / "train.json").write_text(json.dumps(report, indent=2, allow_nan=False))
    return report


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("private", "synthetic", "teacher", "out"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--epochs", type=int, default=9)
    train(**vars(parser.parse_args()))
