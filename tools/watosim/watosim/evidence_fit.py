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
"""Fit and select the measured LiDAR expert without reading a test partition."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import torch
from torch.nn import functional as F

from .branch_model import save, scores
from .evidence import Evidence, _digest, data, references, shifted

CUTS = np.array(
    [
        0.05,
        0.1,
        0.15,
        0.2,
        0.25,
        0.3,
        0.35,
        0.4,
        0.45,
        0.5,
        0.55,
        0.6,
        0.65,
        0.7,
        0.75,
        0.8,
        0.85,
        0.9,
    ],
    dtype="f",
)


def choose(scores, truth):
    """Maximize pooled F1 on validation without counting empty voxels in the objective."""
    m = scores >= CUTS.min()
    selected = scores[m]
    actual = truth[m]
    pos = truth.sum()

    def measure(t):
        yes = selected >= t
        return (2 * actual[yes].sum() / max(1, pos + yes.sum()), float(t))

    best = max(map(measure, CUTS))
    return {"pooled_f1": float(best[0]), "cut": best[1]}


def fit(source, out, epochs=10):
    torch.manual_seed(912)
    torch.set_num_threads(2)
    _, p, u, y, tns = data(source, "train", "fit")
    vx, vp, vu, vy, vns = data(source, "validation", "fit")
    if vns.max() + 250_000_000 > tns.min():
        raise ValueError("Insufficient time guard")
    model = Evidence()
    optim = torch.optim.AdamW(model.parameters(), lr=0.003)
    out.mkdir(exist_ok=True, parents=True)
    report = {
        "seed": 912,
        "train_windows": len(p),
        "validation_windows": len(vp),
        "parameters": sum(v.numel() for v in model.parameters()),
        "epochs": [],
        "source": json.loads((source / "fit.json").read_text()),
    }
    highest = -1.0
    for epoch in range(epochs):
        model.train()
        total = 0.0
        for i in torch.randperm(len(p)).split(16):
            obs, label = p[i], y[i]
            if torch.rand(1).item() < 0.5:
                obs = obs.flip(-2)
                label = label.flip(-2)
            logits = model.logits(obs, u[i])
            # Nearby cells are highly imbalanced. Retain a proper classification term
            # alongside a soft overlap term on occupied cells.
            prob = logits.sigmoid()
            overlap = 2 * (prob * label).sum() / (prob.sum() + label.sum()).clamp_min(1)
            bce = F.binary_cross_entropy_with_logits(
                logits, label, pos_weight=logits.new_tensor(2.0)
            )
            loss = bce + 0.019 * (1 - overlap)
            optim.zero_grad(set_to_none=True)
            loss.backward()
            optim.step()
            total += float(loss.detach()) * len(i)
        model.eval()
        with torch.inference_mode():
            raw = model.logits(vp, vu).sigmoid()
        quality = scores(raw, vy)["f1"]
        print(epoch + 1, total / len(p), quality, flush=True)
        report["epochs"].append({"epoch": epoch + 1, "loss": total / len(p), "f1": quality})
        if np.mean(quality) > highest:
            highest = np.mean(quality)
            snapshot = {k: v.detach().clone() for k, v in model.state_dict().items()}
            report["selected_epoch"] = epoch + 1
    model.load_state_dict(snapshot)
    with torch.inference_mode():
        raw = model.logits(vp, vu).sigmoid()
    ref = references(vx, vp, vu)
    report["baselines"] = {}
    for key, pred in {**ref, "neural": raw}.items():
        tuning = choose(pred.numpy(), vy.numpy())
        report["baselines"][key] = {**tuning, "f1": scores(shifted(pred, tuning["cut"]), vy)["f1"]}
    print(report["baselines"], flush=True)
    proposals = []
    for neural in range(11):
        for union in range(0, 11 - neural, 2):
            weights = [neural / 10, union / 10, (10 - neural - union) / 10]
            mixed = (
                raw * weights[0]
                + ref["point_union"] * weights[1]
                + ref["point_density"] * weights[2]
            )
            tuning = choose(mixed.numpy(), vy.numpy())
            proposals.append({"weights": weights, **tuning})
    selected = max(proposals, key=lambda d: d["pooled_f1"])
    model.calibration.copy_(torch.tensor([*selected["weights"], selected["cut"]]))
    report["calibration"] = selected
    with torch.inference_mode():
        report["validation"] = scores(model(vp, vu), vy)
    report["selection"] = "epoch by mean F1 at .5, then joint threshold and mixture by pooled F1"
    save(model, out / "evidence.npz")
    report["checkpoint_sha256"] = _digest(out / "evidence.npz")
    (out / "fit.json").write_text(json.dumps(report, indent=2, allow_nan=False))
    print(selected, report["validation"]["f1"], flush=True)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("source", "out"):
        parser.add_argument(key, type=Path)
    fit(**vars(parser.parse_args()))
