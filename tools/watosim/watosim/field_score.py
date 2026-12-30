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
"""Evaluate a frozen field and a shadow policy on untouched windows."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
from time import perf_counter

import numpy as np
import torch

from .branch_data import HORIZONS, POLICIES
from .branch_model import scores
from .field_model import _tensors, load, split_check


def corridor(y):
    """Count occupied returns 2.5-15 m ahead, within 1.5 m of each proposed centreline."""
    return (y[..., 15:21, 5:30] >= 0.5).sum(dim=(-3, -2, -1)).float().mean(-1)


def policy(p, y):
    """A ranking experiment, never sent to the vehicle or used as collision truth."""
    pred = corridor(p).reshape(-1, 4)
    target = corridor(y).reshape(-1, 4)
    chosen = pred.argmin(1)
    actual = target.gather(1, chosen[:, None]).flatten()
    best = target.amin(1)
    return {
        "anchors": len(pred),
        "minimum_return_cost_tied_best_count": int((actual <= best + 1e-6).sum()),
        "action_counts": dict(
            zip(POLICIES, torch.bincount(chosen, minlength=4).tolist(), strict=True)
        ),
        "mean_excess_returns": float((actual - best).mean()),
        "always_maintain_excess": float((target[:, 0] - best).mean()),
        "informative_anchors": int((target.amax(1) > best).sum()),
    }


def _shift(p, t):
    return torch.sigmoid(torch.logit(p, eps=1e-6) - torch.logit(p.new_tensor(t)))


def _report(net, cal, x, u, y, *, save=None):
    branch = u.ndim == 4
    if branch:
        x = x.repeat_interleave(4, dim=0)
        u = u.flatten(0, 1)
        y = y.flatten(0, 1)

    def evaluate(obs):
        with torch.inference_mode():
            out = [net.experts(a, b) for a, b in zip(obs.split(16), u.split(16), strict=True)]
            return [torch.cat(p) for p in zip(*out, strict=True)]

    adapted, prior, history, rigid, flow = evaluate(x)
    a, b, c, t = net.blend
    mixed = adapted * a + prior * b + history * c
    pred = _shift(mixed, float(t))
    preds = {
        "field": pred,
        "neural_raw": adapted,
        "prior": prior,
        "rigid": rigid,
        "rigid_matched": _shift(rigid, cal["matched_rigid"]["cut"]),
        "union_matched": _shift(history, cal["matched_history"]["cut"]),
    }
    if branch:
        preds["repeat_maintain"] = pred[::4].repeat_interleave(4, dim=0)
    masked = {}
    for label, k, n in (("rgb", 3, 7), ("radar", 7, 9)):
        z = x.clone()
        band = z.reshape(-1, 3, 9, 36, 72)[:, :, k:n]
        if not band.count_nonzero():
            continue
        band.zero_()
        m, o, h, *_ = evaluate(z)
        masked[label] = scores(_shift(m * a + o * b + h * c, float(t)), y)["f1"]
    report = {
        "anchors": len(y) // (4 if branch else 1),
        "target_grids": len(y) * 3,
        "hits": y.sum((0, 2, 3, 4)).int().tolist(),
        "models": {k: scores(p, y) for k, p in preds.items()},
        "masked_f1": masked,
        "effective_flow_rms_mps": float(flow.square().mean().sqrt()),
    }
    if branch:
        report["rank_only"] = {
            k: policy(p, y)
            for k, p in preds.items()
            if k in ("field", "prior", "rigid", "rigid_matched")
        }
    if save is not None:
        np.savez_compressed(
            save,
            y=y.numpy().astype("u1"),
            u=u.numpy(),
            p=pred.numpy(),
            rigid=rigid.numpy(),
            flow=flow.numpy().astype("f2"),
        )
    return report


def evaluate(private, synthetic, trials, folder, out):
    torch.set_num_threads(2)
    cal = json.loads((folder / "calibration.json").read_text())
    digest = hashlib.sha256((folder / "field.npz").read_bytes()).hexdigest()
    if digest != cal["checkpoint_sha256"]:
        raise ValueError("The selected field checkpoint was modified")
    net = load(folder / "field.npz")
    out.mkdir(exist_ok=True, parents=True)
    with np.load(private, allow_pickle=False) as d:
        split_check(d)
        field = _report(net, cal, *_tensors(d, ["test_x", "test_u", "test_y"]))
        print("Real", field["models"]["field"]["f1"], field["models"]["rigid"]["f1"], flush=True)
    with np.load(synthetic, allow_pickle=False) as d:
        np.testing.assert_array_equal(d["seeds"][326:], np.arange(9036, 9094))
        synth = _report(
            net, cal, *(torch.as_tensor(d[k][326:], dtype=torch.float32) for k in ["x", "u", "y"])
        )
        print(
            "Synthetic", synth["models"]["field"]["f1"], synth["models"]["rigid"]["f1"], flush=True
        )
    rows = {}
    moments = []
    for scenario, seed in {
        "reactive": 41,
        "cycle": 4101,
        "merge": 4102,
        "junction": 4103,
        "fleet": 4104,
    }.items():
        with np.load(trials / (scenario + ".npz"), allow_pickle=False) as d:
            if int(d["seed"]) != seed or len(set(d["sha"])) != len(d["sha"]):
                raise ValueError("Expected distinct observations for the designated seed")
            x, u, y = _tensors(d, ["x", "u", "y"])
        moments.append((x, u, y))
        r = _report(
            net, cal, x, u, y, save=(out / "reactive.npz") if scenario == "reactive" else None
        )
        rows[scenario] = {"seed": seed, **r}
        print(scenario, r["models"]["field"]["f1"], r["models"]["rigid"]["f1"], flush=True)
    overall = _report(net, cal, *[torch.cat(z) for z in zip(*moments, strict=True)])
    print("All", overall["models"]["field"]["f1"], overall["models"]["rigid"]["f1"], flush=True)
    timings = []
    with torch.inference_mode():
        for i in range(35):
            t = perf_counter()
            net(x[i % len(x) : i % len(x) + 1].expand(4, -1, -1, -1), u[i % len(x)])
            if i >= 5:
                timings.append((perf_counter() - t) * 1e3)
    report = {
        "mode": "offline_advisory",
        "horizons_s": HORIZONS,
        "checkpoint_sha256": digest,
        "real_held_out": field,
        "synthetic_held_out": synth,
        "simulated_by_scene": rows,
        "simulated_pooled": overall,
        "inference_cpu_ms": {
            "n": len(timings),
            "median": np.median(timings),
            "p95": np.percentile(timings, 95),
        },
    }
    (out / "metrics.json").write_text(json.dumps(report, indent=2, allow_nan=False))
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("private", "synthetic", "trials", "folder", "out"):
        parser.add_argument(name, type=Path)
    evaluate(**vars(parser.parse_args()))
