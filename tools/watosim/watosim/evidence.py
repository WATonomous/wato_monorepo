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
"""Action-conditioned LiDAR support model. Continuous reprojection precedes voxelization."""

from __future__ import annotations

import hashlib
from pathlib import Path

import numpy as np
import torch
from torch import nn

from .branch_data import HORIZONS
from .branch_model import grids, warp
from .evidence_data import PART4, ROLES, project_history, validate

SHAPE = (3, 3, 36, 72)


def _digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def data(folder, key, role):
    if key not in ROLES[role]:
        raise ValueError("Wrong partition for requested operation")
    with np.load(Path(folder) / (key + ".npz"), allow_pickle=False) as d:
        if str(d["role"]) != key or (str(d["source"]) == PART4) != (role != "other"):
            raise ValueError("Mismatched partition or source")
        ns = d["ns"]
        validate(ns, ROLES[role][key])
        x, p, u, y = tuple(torch.from_numpy(d[k]).float() for k in ("x", "p", "u", "y"))
    for arr, shape in zip(
        (x, p, u, y), [(27, 36, 72), (3, 12, 36, 72), (3, 6), SHAPE], strict=True
    ):
        if arr.shape != (len(ns), *shape) or not torch.isfinite(arr).all():
            raise ValueError("Invalid evidence tensor")
    return x, p, u, y, ns


def references(x, p, u):
    """All comparisons see exactly the same three past sweeps and future query poses."""
    g = grids(u)
    history = x.reshape(-1, 3, 9, 36, 72)[:, :, :3]
    aligned = p[:, :, :9].reshape(-1, 3, 3, 3, 36, 72)
    return {
        "rigid": warp(history[:, -1], g).reshape(-1, *SHAPE),
        "grid_union": warp(history.amax(1), g).reshape(-1, *SHAPE),
        "point_latest": aligned[:, :, -1],
        "point_union": aligned.amax(2),
        "point_support": aligned.mean(2),
        "point_density": p[:, :, 9:],
    }


class Evidence(nn.Module):
    """Local residual logits over continuous-point history, with no future inputs."""

    def __init__(self):
        super().__init__()
        self.readout = nn.Sequential(
            nn.Conv2d(17, 16, 3, padding=1),
            nn.SiLU(),
            nn.Conv2d(16, 16, 3, padding=1),
            nn.SiLU(),
            nn.Conv2d(16, 12, 3, padding=2, dilation=2),
            nn.SiLU(),
            nn.Conv2d(12, 3, 1),
        )
        # [learned, reprojected union, density, cut] selected using validation only.
        self.register_buffer("calibration", torch.tensor([1.0, 0.0, 0.0, 0.5]))

    def logits(self, p, u):
        if p.shape[1:] != (3, 12, 36, 72) or u.shape != (len(p), 3, 6):
            raise ValueError("Expected three query grids and three 6D rollouts")
        f = p.flatten(0, 1)
        dt = p.new_tensor(HORIZONS).repeat(len(p))
        motion = u.flatten(0, 1)
        xy = torch.meshgrid(
            torch.linspace(-1, 1, 36, device=p.device),
            torch.linspace(0, 1, 72, device=p.device),
            indexing="ij",
        )
        geometry = torch.stack([xy[0].abs(), xy[1]])[None].expand(len(f), -1, -1, -1)
        condition = torch.stack([dt, motion[:, 0] / 12, motion[:, 2].abs()], 1)
        context = condition[:, :, None, None].expand(-1, -1, 36, 72)
        residual = self.readout(torch.cat([f, geometry, context], 1))
        hits = f[:, :9].reshape(len(f), 3, 3, 36, 72)
        base = -4.0 + 1.5 * hits.amax(1) + 0.55 * hits.sum(1) + 2 * f[:, 9:]
        return (base + residual).reshape(-1, *SHAPE)

    def forward(self, p, u):
        neural = self.logits(p, u).sigmoid()
        a, b, c, cut = self.calibration
        union = p[:, :, :9].reshape(-1, 3, 3, 3, 36, 72).amax(2)
        mixed = a * neural + b * union + c * p[:, :, 9:]
        return shifted(mixed, cut)


def shifted(p, cut):
    return torch.sigmoid(
        torch.logit(p, eps=1e-6) - torch.logit(torch.as_tensor(cut, dtype=p.dtype, device=p.device))
    )


def load(file):
    model = Evidence()
    with np.load(file, allow_pickle=False) as d:
        params = {key: torch.from_numpy(d[key]) for key in d.files}
    if not all(torch.isfinite(v).all() for v in params.values()):
        raise ValueError("Non-finite evidence checkpoint")
    model.load_state_dict(params)
    cal = model.calibration
    if (cal[:3] < 0).any() or abs(cal[:3].sum() - 1) > 1e-5 or not 0 < cal[3] < 1:
        raise ValueError("Invalid history weights or decision threshold")
    return model.eval()


@torch.inference_mode()
def predict(net, packets, moves):
    if len(packets) != 3 or any(
        b[0] - a[0] != 200_000_000 for a, b in zip(packets[:-1], packets[1:], strict=True)
    ):
        raise ValueError("Expected three time-ordered 5 Hz observations")
    projected = project_history(packets, moves)
    out = net(torch.as_tensor(projected), torch.as_tensor(moves, dtype=torch.float32)).numpy()
    if not np.isfinite(out).all():
        raise ValueError("Non-finite evidence forecast")
    return out


EXPERTS = ("field", "evidence", "grid_union", "point_union")


def combine(predictions, settings):
    """Fuse calibrated experts with a fixed validation-only operating point."""
    weights = settings["weights"]
    if (
        len(weights) != len(EXPERTS)
        or not all(0 <= w <= 1 for w in weights)
        or abs(sum(weights) - 1) > 1e-6
        or not 0 < settings["cut"] < 1
    ):
        raise ValueError("Invalid expert calibration")
    value = sum(predictions[k] * w for k, w in zip(EXPERTS, weights, strict=True) if w > 0)
    return shifted(value, settings["cut"])


class Advisory:
    def __init__(self, tile):
        import json

        tile = Path(tile)
        policy = json.loads((tile / "evidence.json").read_text())
        if (
            policy["experts"] != list(EXPERTS)
            or policy["field_sha256"] != _digest(tile / "field.npz")
            or policy["evidence_sha256"] != _digest(tile / "evidence.npz")
        ):
            raise ValueError("Advisory model or expert order differs from calibration")
        self.model = load(tile / "evidence.npz")
        self.config = policy["simulated"]["selected"]
        self.active = policy["use_for_simulation"]
        if self.active is not all(v["passes"] for v in policy["gates"].values()):
            raise ValueError("Advisory activation disagrees with release gate")
        self.history = None
        self.digest = policy["evidence_sha256"]

    @torch.inference_mode()
    def forecast(self, packets, moves, field):
        from .branch_data import align, returns

        if len(packets) != 3 or any(
            b[0] - a[0] != 200_000_000 for a, b in zip(packets[:-1], packets[1:], strict=True)
        ):
            raise ValueError("Expected three synchronized sweeps")
        p = torch.as_tensor(project_history(packets, moves))
        u = torch.as_tensor(moves, dtype=torch.float32)
        self.history = p[:, :, 6:9].numpy()
        raw = self.model(p, u)
        hits = np.maximum.reduce([returns(align(q[2], q[1], packets[-1][1])) for q in packets])
        union = warp(torch.tensor(hits).expand(len(u), -1, -1, -1), grids(u)).reshape(-1, *SHAPE)
        fused = combine(
            {
                "field": torch.as_tensor(field, dtype=torch.float32),
                "evidence": raw,
                "grid_union": union,
                "point_union": p[:, :, :9].reshape(-1, 3, 3, 3, 36, 72).amax(2),
            },
            self.config,
        )
        if not torch.isfinite(fused).all():
            raise ValueError("Non-finite evidence forecast")
        return fused.numpy()
