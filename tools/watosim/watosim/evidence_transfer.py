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
"""Measure the v2.1 frozen roof forecast on separate, pre-specified Ring Road clips."""

from __future__ import annotations

import argparse
import hashlib
import json
import re
from pathlib import Path

import numpy as np

from .evidence_data import PART4, ROLES

FROZEN = "3d8f1f3bf82eaafd985ab241570a306c1b66b073483c90fad7a3e392b744e877"
METHODS = {
    "candidate": "Candidate",
    "field": "Existing field",
    "grid_union_tuned": "Warped history",
    "point_latest_tuned": "Latest points",
    "point_union_tuned": "Point union",
    "evidence": "Expert alone",
}


def slices(ns, speed):
    """Thin greedily on actual observation-to-label bounds, preserving entire windows."""
    if len(speed) != len(ns) or not np.isfinite(speed).all() or np.any(speed < 0):
        raise ValueError("Invalid history speed")
    keep = np.zeros(len(ns), dtype=bool)
    end = -1
    for i, (start, _, finish) in enumerate(ns):
        if start > end:
            keep[i] = True
            end = finish
    return {
        "all": np.ones(len(ns), dtype=bool),
        "disjoint": keep,
        "stopped": speed <= 0.25,
        "slow": (speed > 0.25) & (speed <= 5),
        "faster": speed > 5,
    }


def _sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _counts(frames, mask):
    return {
        "anchors": int(mask.sum()),
        "hits": frames["hits"][mask].sum(0).tolist(),
        "methods": {k: frames[k][mask].sum(0).tolist() for k in METHODS},
    }


def merge(groups):
    """Pool integer counts across clips. Each method stores [TP, predicted] per horizon."""
    return {
        "anchors": sum(g["anchors"] for g in groups),
        "hits": np.sum([g["hits"] for g in groups], axis=0).tolist(),
        "methods": {k: np.sum([g["methods"][k] for g in groups], axis=0).tolist() for k in METHODS},
    }


def metrics(group, method):
    tp, predicted = np.array(group["methods"][method]).T
    hits = np.asarray(group["hits"])
    if (
        tp.shape != (3,)
        or hits.shape != (3,)
        or not np.issubdtype(hits.dtype, np.integer)
        or not np.issubdtype(tp.dtype, np.integer)
        or np.any(tp < 0)
        or np.any(tp > predicted)
        or np.any(tp > hits)
    ):
        raise ValueError("Invalid hit counts")
    return {
        "precision": tp.sum() / max(1, predicted.sum()),
        "recall": tp.sum() / max(1, hits.sum()),
        "f1": 2 * tp / np.maximum(1, predicted + hits),
        "pooled_f1": 2 * tp.sum() / max(1, predicted.sum() + hits.sum()),
    }


def passed(group):
    new = metrics(group, "candidate")
    return all(
        new["pooled_f1"] >= baseline["pooled_f1"] and np.min(new["f1"] - baseline["f1"]) >= -0.02
        for baseline in (metrics(group, k) for k in ("field", "grid_union_tuned"))
    )


def _observe(net, old, config, x, p, u, y):
    from .evidence import combine, shifted
    from .evidence_eval import assess

    preds, truth = assess(net, old, (x, p, u, y))
    values = {
        "candidate": combine(preds, config["selected"]),
        "field": preds["field"],
        "evidence": preds["evidence"],
    }
    for key in ("grid_union", "point_latest", "point_union"):
        values[key + "_tuned"] = shifted(preds[key], config["tuned"][key]["cut"])
    target = truth > 0
    counts = {"hits": target.sum((2, 3, 4)).numpy()}
    for key, value in values.items():
        hit = value >= 0.5
        counts[key] = np.stack(
            [(hit & target).sum((2, 3, 4)).numpy(), hit.sum((2, 3, 4)).numpy()], axis=-1
        )
    return counts


def score(tile, model, folder, part, sha256, out, *, offset_s=0):
    import torch

    from .evidence import data, load
    from .field_model import load as prior

    torch.set_num_threads(1)
    if _sha(model / "frozen.json") != FROZEN:
        raise ValueError("Expected frozen v2.1 operating points")
    cfg = json.loads((model / "frozen.json").read_text())
    if cfg["field_sha256"] != _sha(tile / "field.npz") or cfg["evidence_sha256"] != _sha(
        model / "evidence.npz"
    ):
        raise ValueError("Checkpoint mismatch")
    role = "score" if part == 4 else "other"
    source = json.loads((folder / f"{role}.json").read_text())
    if (
        not re.fullmatch("[0-9a-f]{64}", sha256)
        or source["source_sha256"] != sha256
        or (sha256 == PART4) != (part == 4)
        or source.get("offset_s", 0) != offset_s
        or source["role"] != role
        or list(source["found"]) != list(ROLES[role])
    ):
        raise ValueError("Unexpected recording or split")

    net, old = load(model / "evidence.npz"), prior(tile / "field.npz")
    groups = {}
    with torch.inference_mode():
        for key in ROLES[role]:
            with np.load(folder / (key + ".npz"), allow_pickle=False) as archive:
                if str(archive["source"]) != sha256:
                    raise ValueError("Source digest differs from archive")
            x, p, u, y, ns = data(folder, key, role)
            if len(ns) != source["found"][key]["windows"]:
                raise ValueError("Archive and manifest window counts differ")
            frames = _observe(net, old, cfg["measured"], x, p, u, y)
            for name, mask in slices(ns, u[:, 0, 4].numpy()).items():
                groups.setdefault(name, []).append(_counts(frames, mask))
    report = {
        "part": part,
        "frozen_sha256": FROZEN,
        "source_sha256": sha256,
        "intervals": source["found"],
        "groups": {name: merge(items) for name, items in groups.items()},
    }
    check(report)
    if offset_s:
        report["exploratory_offset_s"] = offset_s
    with out.open("x") as stream:
        json.dump(report, stream, allow_nan=False, separators=(",", ":"))
    print(part, report["groups"]["all"]["anchors"], "anchors")


def check(report):
    role = "score" if report["part"] == 4 else "other"
    if (
        report["frozen_sha256"] != FROZEN
        or not re.fullmatch("[0-9a-f]{64}", report["source_sha256"])
        or (report["source_sha256"] == PART4) != (role == "score")
        or report["intervals"].keys() != ROLES[role].keys()
    ):
        raise ValueError("Wrong source, policy or interval")
    count = 0
    for key, region in report["intervals"].items():
        lo, hi = ROLES[role][key]
        a, b = region["actual_s"]
        if (
            region["bounds_s"] != [lo, hi]
            or not lo <= a < b < hi
            or region["windows"] < 5
            or not 0 <= region["target_jitter_ms"] <= 26.001
        ):
            raise ValueError("Clip coverage failed validation")
        count += region["windows"]
    groups = report["groups"]
    if (
        groups["all"]["anchors"] != count
        or merge([groups[k] for k in ("stopped", "slow", "faster")]) != groups["all"]
        or not 0 < groups["disjoint"]["anchors"] <= count
    ):
        raise ValueError("Group counts do not match the clip")
    for group in groups.values():
        for k in METHODS:
            metrics(group, k)


def read(folder):
    reports = {}
    seen = set()
    for part in range(5):
        path = folder / f"part{part}.json"
        if not path.is_file():
            continue
        report = json.loads(path.read_text())
        check(report)
        if "exploratory_offset_s" in report:
            raise ValueError("Exploratory clips must stay separate")
        if report["part"] != part or report["source_sha256"] in seen:
            raise ValueError("Duplicate or mislabeled source")
        seen.add(report["source_sha256"])
        reports[part] = report
    return reports


def summary(folder):
    reports = read(folder)
    external = [d["groups"] for part, d in reports.items() if part < 4]
    if not external:
        raise ValueError("At least one scored transfer clip is required")
    pooled = {name: merge([clip[name] for clip in external]) for name in external[0]}
    total = pooled["all"]
    pooled["moving"] = merge([pooled["slow"], pooled["faster"]])
    part_ids = ", ".join(str(i) for i in reports if i < 4)
    c = metrics(total, "candidate")
    b = metrics(total, "field")
    lines = [
        "# Frozen forecast on Ring Road clips",
        "",
        f"The transfer set contains **{total['anchors']:,} anchors and "
        f"{total['anchors'] * 3:,} future grids**. The included recording "
        f"{'parts are' if len(external) > 1 else 'part is'} {part_ids}. "
        "All clips come from the same drive. Overlapping windows reuse observations and "
        "labels. They cannot establish performance on a different day or site.",
        "",
        f"The candidate matched **{c['recall']:.1%}** of the {sum(total['hits']):,} "
        f"observed hit voxels. The existing field matched {b['recall']:.1%}. "
        f"Of the candidate’s predictions, {c['precision']:.1%} matched a measured hit, "
        f"compared with {b['precision']:.1%} for the field.",
        "",
        "## Hit-voxel F1 by clip",
        "",
        "Parts 0–3 use the first 39 seconds from the first roof scan. Part 4 uses only its "
        "two reserved test intervals at 9–13 and 18–21 seconds. It appears for comparison "
        "and contributes no counts to the transfer totals. Click a part number for its counts.",
        "",
        "| Part | Anchors | Candidate | Field | Warped history | Latest | Union | Expert | Rule |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---|",
    ]
    for part in range(5):
        if part not in reports:
            lines.append(f"| {part} | — | — | — | — | — | — | — | Unscored |")
            continue
        group = reports[part]["groups"]["all"]
        cells = " | ".join(f"{metrics(group, k)['pooled_f1']:.4f}" for k in METHODS)
        verdict = "Pass" if passed(group) else "Fail"
        lines.append(f"| [{part}](part{part}.json) | {group['anchors']} | {cells} | {verdict} |")
    lines += [
        "",
        "The pre-existing comparison rule requires at least the pooled F1 of both the field "
        "and warped history, with at most 0.02 loss at each horizon. Validation selected "
        "warped history. Latest and union project one and three point clouds into each "
        "future frame. The expert is the learned component alone. No comparison here changes "
        "the [advisory release decision](../../../ring-road/evidence.json).",
        "",
        "## Usable coverage",
        "",
        "Bounds run from the earliest retained input to the final target, in seconds "
        "since the first roof scan. Gaps can occur within each span. Near-stationary "
        "anchors have a speed estimate at or below 0.25 m/s.",
        "",
        "| Part | Source bounds (s) | Near-stationary | Moving | Max timing error (ms) |",
        "|---|---|---:|---:|---:|",
    ]
    for part, item in reports.items():
        intervals = list(item["intervals"].values())
        spans = ", ".join(f"{a:.2f}–{b:.2f}" for a, b in (i["actual_s"] for i in intervals))
        error = max(i["target_jitter_ms"] for i in intervals)
        stopped = item["groups"]["stopped"]["anchors"]
        moving = item["groups"]["all"]["anchors"] - stopped
        lines.append(f"| {part} | {spans} | {stopped} | {moving} | {error:.2f} |")
    lines += [
        "",
        "## Transfer totals",
        "",
        "Pooled metrics add counts across clips and horizons. Each clip contributes in "
        "proportion to its observed plus predicted hits. This weight varies by method, so "
        "a method can win every clip and lose on pooled F1. The final column gives each "
        "clip equal weight by averaging its pooled F1.",
        "",
        "| Method | +0.4 s | +0.8 s | +1.2 s | Precision | Recall | Pooled F1 | Mean clip F1 |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for k, title in METHODS.items():
        m = metrics(total, k)
        average = np.mean([metrics(d["all"], k)["pooled_f1"] for d in external])
        cells = " | ".join(
            f"{v:.4f}" for v in [*m["f1"], m["precision"], m["recall"], m["pooled_f1"], average]
        )
        lines.append(f"| {title} | {cells} |")
    lines += [
        "",
        "## Motion and overlap checks",
        "",
        "The first three rows partition all transfer anchors by speed estimated over the "
        "preceding 0.4 seconds, capped at 25 m/s. All moving combines both speed bands "
        "above 0.25 m/s. The last row separately keeps the earliest "
        "complete window and each next window whose first input follows the previous final "
        "label. This reduces reuse within each clip. The vehicle, road and sensors are shared.",
        "",
        "| Subset | Anchors | Candidate | Field | Warped history | Latest | Union | Expert |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for name, title in [
        ("stopped", "≤0.25 m/s"),
        ("slow", ">0.25 to 5 m/s"),
        ("faster", ">5 m/s"),
        ("moving", "All moving"),
        ("disjoint", "Disjoint windows"),
    ]:
        g = pooled[name]
        cells = " | ".join(
            f"{metrics(g, k)['pooled_f1']:.4f}" if g["anchors"] else "—" for k in METHODS
        )
        lines.append(f"| {title} | {g['anchors']} | {cells} |")
    lines += [
        "",
        "The [separate moving example from Part 0]"
        "(../../../docs/evidence.md#exploratory-moving-segment-from-part-0) "
        "is excluded from every table above.",
        "",
        "Each clip JSON stores three reference hit counts per group. Each method stores "
        "three pairs of true positives and predicted hits in order of increasing horizon. "
        "Empty groups receive no score.",
        "",
        "These scores measure future observed LiDAR returns. A missing hit may reflect "
        "occlusion. This benchmark cannot establish collision safety. See the "
        "[evaluation procedure](../../../docs/evidence.md#transfer-across-recording-parts).",
        "",
    ]
    return "\n".join(lines)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    cmd = parser.add_subparsers(required=True)
    p = cmd.add_parser("score")
    for arg in ("tile", "model", "folder", "out"):
        p.add_argument(arg, type=Path)
    p.add_argument("--part", type=int, choices=range(5), required=True)
    p.add_argument("--sha256", required=True)
    p.set_defaults(fn=score)
    p = cmd.add_parser("summary")
    p.add_argument("folder", type=Path)
    p.set_defaults(fn=lambda folder: print(summary(folder), end=""))
    args = vars(parser.parse_args())
    args.pop("fn")(**args)
