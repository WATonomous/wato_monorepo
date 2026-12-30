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
"""Independent margin check for the frozen queue screen. The simulation stays unchanged."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from .sweeps import _digest, _folder, _report, combine, promote, run_shard
from .traffic_batch import BRANCHES, load_model

# Fixed prior to drawing new cases. One 10 Hz controller update at 13 m/s,
# plus one 20 cm occupied cell for geometry. A triage rule, not a guarantee.
MARGIN_M = 1.5
SEEDS = (7043, 9931)
COUNT = 4096
PER_STRATUM = 4
STRATA = ("overlap", "within_margin", "one_to_two_margins", "beyond_two_margins")


def clearance(metrics):
    """Minimum of the four adjacent gaps, for each branch of each queue."""
    if (
        metrics.ndim != 3
        or metrics.shape[1:] != (len(BRANCHES), 8)
        or not np.isfinite(metrics).all()
    ):
        raise ValueError("Expected finite queue metrics")
    return metrics[:, :, :4].min(axis=2)


def strata(gaps):
    # Sample queues, never individual variants. The most critical branch sets the stratum.
    return np.searchsorted([0.0, MARGIN_M, 2 * MARGIN_M], gaps.min(axis=1), side="left")


def sample(gaps, seed):
    labels = strata(gaps)
    selected = []
    for n, name in enumerate(STRATA):
        ids = np.flatnonzero(labels == n).tolist()
        if len(ids) < PER_STRATUM:
            raise ValueError(f"Not enough queues in {name}")

        def priority(i):
            return hashlib.sha256(f"triage/{seed}/{i}".encode()).digest()

        selected.extend((i, name) for i in sorted(ids, key=priority)[:PER_STRATUM])
    return selected


def confirm(seed, folder, tile, workers):
    folder = _folder(folder)
    part = folder / "screen"
    run_shard(out=part, count=COUNT, seed=seed, device="cpu")
    cfg, params, metrics, _ = combine([part])
    selected = sample(clearance(metrics), seed)
    _report(folder / "plan.json", selected)
    print("Selected", seed, selected, flush=True)
    selection, results = promote(
        cfg, params, metrics, selected, tile, load_model()[0], folder, workers
    )
    _report(folder / "checks.json", {"config": cfg, "selection": selection, "confirmed": results})


def workload(gaps):
    """Exact screen counts, with and without coupling the three interventions."""
    data = {"branches": int(gaps.size), "queues": len(gaps)}
    for key, radius in (("overlap", 0.0), ("margin", MARGIN_M)):
        mask = gaps <= radius
        queues = int(mask.any(axis=1).sum())
        data[key] = {
            "flags": int(mask.sum()),
            "queues": queues,
            "paired_runs": queues * len(BRANCHES),
        }
    return data


def records(cfg, gaps, checks):
    """Align complete intervention triplets by seed, case and branch."""
    if cfg != checks["config"] or len(gaps) != cfg["count"]:
        raise ValueError("Mismatched campaign")
    results = {}
    reasons = {}
    for row in checks["selection"]:
        i = row["id"]
        if i in reasons or not 0 <= i < len(gaps):
            raise ValueError("Invalid case selection")
        reasons[i] = row["reason"]
    for row in checks["confirmed"]:
        i = row["id"]
        branch = row["branch"]
        key = (i, branch)
        if key in results or i not in reasons or branch not in BRANCHES:
            raise ValueError("Duplicate or mismatched branch")
        hit = "contact" in row["issues"] or "actor_overlap" in row["issues"]
        if not hit and (row["ticks"] != round(cfg["seconds"] * 60) or row["end"] != "duration"):
            raise ValueError("Incomplete confirmation without contact")
        results[key] = {
            "seed": cfg["seed"],
            "id": i,
            "branch": branch,
            "selection": reasons[i],
            "gap_m": float(gaps[i, BRANCHES.index(branch)]),
            "queue_gap_m": float(gaps[i].min()),
            "hit": hit,
            **{
                k: row[k]
                for k in (
                    "contact_s",
                    "contact_labels",
                    "issues",
                    "ticks",
                    "scan_sha256",
                    "trace_sha256",
                )
            },
        }
    if not reasons or len(results) != len(reasons) * len(BRANCHES):
        raise ValueError("Missing confirmation branches")
    return [results[i, b] for i in reasons for b in BRANCHES]


def comparison(rows):
    """Unweighted audit counts. Stratified sampling changes class prevalence."""
    data = {"runs": len(rows), "contacts": sum(r["hit"] for r in rows)}
    for method, threshold in (("overlap", 0.0), ("margin", MARGIN_M)):
        for key, name in (("gap_m", method), ("queue_gap_m", "paired_" + method)):
            flagged = [r for r in rows if r[key] <= threshold]
            caught = sum(r["hit"] for r in flagged)
            data[name] = {
                "flags": len(flagged),
                "caught": caught,
                "missed": data["contacts"] - caught,
                "flagged_clear": len(flagged) - caught,
            }
    return data


def assemble(original, trial):
    cfg, _, metrics, _ = combine([original / "rank-0", original / "rank-1"])
    if cfg["seed"] in SEEDS or cfg["model_sha256"] != load_model()[1]:
        raise ValueError("Expected an independent reference with unchanged weights")
    base = clearance(metrics)
    reference = records(cfg, base, json.loads((original / "checks" / "summary.json").read_text()))
    new = []
    all_gaps = []
    for seed in SEEDS:
        folder = trial / str(seed)
        cp, _, raw, _ = combine([folder / "screen"])
        if cp != dict(cfg, count=COUNT, seed=seed):
            raise ValueError("Changed weights or simulation conditions")
        gaps = clearance(raw)
        checks = json.loads((folder / "checks.json").read_text())
        plan = sample(gaps, seed)
        if plan != [(r["id"], r["reason"]) for r in checks["selection"]] or plan != [
            tuple(r) for r in json.loads((folder / "plan.json").read_text())
        ]:
            raise ValueError("Selection differs from the predeclared sample")
        for result in checks["confirmed"]:
            path = folder / f"{result['id']}-{result['branch']}.jsonl.gz"
            if path.name != result["trace"] or _digest(path) != result["trace_sha256"]:
                raise ValueError("Mismatched confirmation trace")
        new.extend(records(cp, gaps, checks))
        all_gaps.append(gaps)
    return {
        "margin_m": MARGIN_M,
        "seeds": list(SEEDS),
        "queues_per_seed": COUNT,
        "per_seed_per_stratum": PER_STRATUM,
        "model_sha256": cfg["model_sha256"],
        "reference": {
            "workload": workload(base),
            "checks": comparison(reference),
            "rows": reference,
        },
        "fresh": {
            "workload": workload(np.concatenate(all_gaps)),
            "checks": comparison(new),
            "by_stratum": {k: comparison([r for r in new if r["selection"] == k]) for k in STRATA},
            "rows": new,
        },
    }


def main():
    from tempfile import TemporaryDirectory

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--original", type=Path, default=Path("reports/sweeps"))
    p.add_argument("--tile", type=Path, default=Path("ring-road"))
    p.add_argument("--workers", type=int, default=2)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument(
        "--keep",
        action="store_true",
        help="Keep complete checks for replay with tools/sweeps_inspector.py",
    )
    args = p.parse_args()
    out = _folder(args.out)
    with TemporaryDirectory() as tmp:
        root = out if args.keep else Path(tmp)
        for seed in SEEDS:
            run = root / str(seed)
            confirm(seed, run, args.tile, args.workers)
            if args.keep:
                checks = json.loads((run / "checks.json").read_text())
                _report(run / "summary.json", dict(checks, rollouts=COUNT * len(BRANCHES)))
        data = assemble(args.original, root)
    _report(out / "summary.json", data)
    print(json.dumps(data["fresh"]["checks"], indent=2))


if __name__ == "__main__":
    main()
