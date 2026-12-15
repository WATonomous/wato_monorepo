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
"""Freeze two operating points on validation, then test without recalibration."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import torch

from .branch_model import scores
from .evidence import EXPERTS, _digest, combine, data, load, references, shifted
from .evidence_data import ROLES
from .evidence_fit import choose
from .field_model import load as prior
from .field_score import policy

SIM = {"validation": range(12001, 12004), "test": range(12011, 12016)}


def simulated(folder, phase):
    cases = {}
    for seed in SIM[phase]:
        with np.load(folder / f"{seed}.npz") as d:
            if int(d["seed"]) != seed:
                raise ValueError("Invalid simulation partition")
            x, p, u, y = (torch.from_numpy(d[k]).float() for k in ("x", "p", "u", "y"))
            cases[str(d["traffic"])] = (
                x.repeat_interleave(4, 0),
                p.flatten(0, 1),
                u.flatten(0, 1),
                y.flatten(0, 1),
            )
    return cases


@torch.inference_mode()
def assess(net, teacher, args):
    x, p, u, y = args
    refs = references(x, p, u)
    parts = []
    original = []
    for a, b, c in zip(x.split(12), p.split(12), u.split(12), strict=True):
        parts.append(net(b, c))
        original.append(teacher(a, c)[0].sigmoid())
    return {**refs, "field": torch.cat(original), "evidence": torch.cat(parts)}, y


def _fit(predictions, truth):
    baselines = {}
    for key, pred in predictions.items():
        entry = choose(pred.numpy(), truth.numpy())
        entry["validation_f1"] = scores(shifted(pred, entry["cut"]), truth)["f1"]
        baselines[key] = entry
    # No convex combination can cross the lowest cut if all experts are below it.
    keep = torch.zeros_like(truth, dtype=torch.bool)
    for k in EXPERTS:
        keep |= predictions[k] >= 0.04999
    reduced = [predictions[k][keep].numpy() for k in EXPERTS]
    label = truth[keep].numpy()
    missed = int(truth.sum() - label.sum())
    label = np.pad(label, (0, missed), constant_values=1)
    best = None
    for a in range(6):
        for b in range(6 - a):
            for c in range(6 - a - b):
                w = [a / 5, b / 5, c / 5, (5 - a - b - c) / 5]
                mix = sum(weight * expert for weight, expert in zip(w, reduced, strict=True))
                trial = {"weights": w, **choose(np.pad(mix, (0, missed)), label)}
                if best is None or trial["pooled_f1"] > best["pooled_f1"]:
                    best = trial
    best["validation_f1"] = scores(combine(predictions, best), truth)["f1"]
    return {"selected": best, "tuned": baselines}


def _join(cases):
    return tuple(torch.cat(tensors) for tensors in zip(*cases.values(), strict=True))


def calibrate(tile, folder, fit, sim):
    torch.set_num_threads(2)
    net = load(folder / "evidence.npz")
    old = prior(tile / "field.npz")
    actual = data(fit, "validation", "fit")[:4]
    real = _fit(*assess(net, old, actual))
    print("Measured", real["selected"], flush=True)
    artificial = _fit(*assess(net, old, _join(simulated(sim, "validation"))))
    print("Simulated", artificial["selected"], flush=True)
    report = {
        "experts": EXPERTS,
        "field_sha256": _digest(tile / "field.npz"),
        "evidence_sha256": _digest(folder / "evidence.npz"),
        "measured": real,
        "simulated": artificial,
        "activation_rule": "Both held-out domains must match the strongest validation-selected history and original field in pooled F1, with <=.02 loss at any horizon vs either. Secondary drives use the same rule.",
        "simulation_validation_seeds": list(SIM["validation"]),
        "simulation_test_seeds": list(SIM["test"]),
        "use_for_simulation": False,
    }
    (folder / "frozen.json").write_text(json.dumps(report, indent=2, allow_nan=False))


def measure(pred, y):
    hits = pred >= 0.5
    positive = y > 0
    tp = int((hits & positive).sum())
    total = int(hits.sum() + positive.sum())
    return {
        **scores(pred, y),
        "pooled_f1": 2 * tp / max(1, total),
        "tp": tp,
        "predicted": int(hits.sum()),
    }


def score(net, old, cases, config, simulation=False):
    baselines = config["tuned"]
    ref = max(
        (k for k in baselines if k not in ("field", "evidence")),
        key=lambda k: baselines[k]["pooled_f1"],
    )
    results = {}
    labels = []
    joined = {}
    for name, batch in cases.items():
        preds, y = assess(net, old, batch)
        labels.append(y)
        mixed = combine(preds, config["selected"])
        metrics = {
            "candidate": mixed,
            "field": preds["field"],
            "evidence": preds["evidence"],
            "rigid": preds["rigid"],
            "history_v20": shifted(preds["grid_union"], 0.15),
        }
        metrics.update({k + "_tuned": shifted(v, baselines[k]["cut"]) for k, v in preds.items()})
        for k, p in metrics.items():
            joined.setdefault(k, []).append(p)
        results[name] = {
            "grids": len(y) * 3,
            "target_hits": int(y.sum()),
            "methods": {k: measure(p, y) for k, p in metrics.items()},
        }
    y = torch.cat(labels)
    methods = {k: measure(torch.cat(v), y) for k, v in joined.items()}
    proposed = methods["candidate"]
    checks = {}
    for key in ("field", ref + "_tuned"):
        baseline = methods[key]
        delta = np.array(proposed["f1"]) - baseline["f1"]
        checks[key] = {
            "delta": delta.tolist(),
            "passes": bool(proposed["pooled_f1"] >= baseline["pooled_f1"] and delta.min() >= -0.02),
        }
    report = {
        "cases": results,
        "anchors": len(y) // (4 if simulation else 1),
        "grids": len(y) * 3,
        "target_hits": int(y.sum()),
        "methods": methods,
        "validation_history": ref,
        "checks": checks,
        "passes": all(c["passes"] for c in checks.values()),
    }
    if simulation:
        report["advisory_cost"] = {
            k: policy(torch.cat(joined[k]), y) for k in ("candidate", "field", ref + "_tuned")
        }
    return report


def evaluate(tile, model, folder, role, out):
    torch.set_num_threads(2)
    cfg = json.loads((model / "frozen.json").read_text())
    if cfg["field_sha256"] != _digest(tile / "field.npz") or cfg["evidence_sha256"] != _digest(
        model / "evidence.npz"
    ):
        raise ValueError("Model changed after calibration")
    net, old = load(model / "evidence.npz"), prior(tile / "field.npz")
    sim = role == "simulated"
    if sim:
        cases = simulated(folder, "test")
    else:
        names = ROLES[role]
        cases = {k: data(folder, k, role)[:4] for k in names}
    report = score(net, old, cases, cfg["simulated" if sim else "measured"], sim)
    report.update(role=role, frozen_sha256=_digest(model / "frozen.json"))
    if not sim:
        report["source"] = json.loads((folder / f"{role}.json").read_text())
    out.parent.mkdir(exist_ok=True, parents=True)
    with out.open("x") as f:
        json.dump(report, f, indent=2, allow_nan=False)
    print(role, report["passes"], report["anchors"], flush=True)
    print({k: round(v["pooled_f1"], 4) for k, v in report["methods"].items()}, flush=True)
    print(report["checks"], flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    subs = parser.add_subparsers(required=True)
    for name, fn, keys in [
        ("freeze", calibrate, ["tile", "folder", "fit", "sim"]),
        ("score", evaluate, ["tile", "model", "folder", "out"]),
    ]:
        p = subs.add_parser(name)
        for key in keys:
            p.add_argument(key, type=Path)
        if name == "score":
            p.add_argument(
                "--role", required=True, choices=["score", "other", "simulated", "corners"]
            )
        p.set_defaults(fn=fn)
    args = vars(parser.parse_args())
    args.pop("fn")(**args)
