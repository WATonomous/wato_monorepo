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
"""Run matched traffic interventions on a tensor device and mine full TileDrive tests."""

from __future__ import annotations

import argparse
import gzip
import hashlib
import json
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .traffic_batch import (
    BRANCHES,
    FIELDS,
    HZ,
    MODEL,
    fit,
    generate,
    load_model,
    rollout,
    scene,
    vehicle_world,
)

METRICS = (
    "rear_gap_m",
    "front_gap_m",
    "lead_van_gap_m",
    "van_pace_gap_m",
    "first_overlap_s",
    "peak_brake_mps2",
    "ego_travel_m",
    "rear_travel_m",
)
SCHEMA = "watosim.queue.v1"


def _report(path, obj):
    with Path(path).open("x") as f:
        json.dump(obj, f, indent=2, allow_nan=False)
        f.write("\n")


def _folder(out):
    out = Path(out)
    out.mkdir(exist_ok=True, parents=True)
    if any(out.iterdir()):
        raise ValueError(f"Choose an unused output directory, {out} is not empty")
    return out


def _digest(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for data in iter(lambda: stream.read(1 << 20), b""):
            h.update(data)
    return h.hexdigest()


def _set_device(name):
    import torch

    if name == "auto":
        name = (
            "cuda"
            if torch.cuda.is_available()
            else "mps"
            if torch.backends.mps.is_available()
            else "cpu"
        )
    if name not in ("cpu", "cuda", "mps"):
        raise ValueError("Select cpu, cuda or mps")
    if name == "mps" and not torch.backends.mps.is_available():
        raise ValueError("Apple MPS unavailable")
    if name == "cuda" and not torch.cuda.is_available():
        raise ValueError("CUDA unavailable")
    return name


def _config(count, seconds, seed, model_hash):
    if not (1 <= count <= 1_000_000 and 0 <= seed < 2**32 and 1 <= seconds <= 8):
        raise ValueError("Expected 1–1,000,000 queues, uint32 seed and duration of 1–8 s")
    if not float(seconds * HZ).is_integer():
        raise ValueError("Duration must end on a screen tick")
    return {
        "schema": SCHEMA,
        "count": count,
        "seconds": float(seconds),
        "seed": seed,
        "model_sha256": model_hash,
        "hz": HZ,
        "branches": list(BRANCHES),
        "fields": list(FIELDS),
        "metrics": list(METRICS),
    }


def run_shard(
    *,
    out,
    count,
    seed=12,
    seconds=8.0,
    shards=1,
    rank=0,
    batch=8192,
    device="auto",
    model=MODEL,
    threads=1,
):
    """Write one independent, untrusted-input-safe NPZ + JSON result pair."""
    import torch

    weights, digest = load_model(model)
    opts = _config(count, seconds, seed, digest)
    if not (1 <= batch <= 65536 and 1 <= threads <= 64 and 0 <= rank < shards <= count):
        raise ValueError("Invalid batch size, thread count or shard index")
    device = _set_device(device)
    out = _folder(out)
    ids = np.arange(rank, count, shards, dtype=np.int64)
    old_threads = torch.get_num_threads()
    elapsed = 0.0
    result = []
    start = time.perf_counter()
    try:
        if device == "cpu":
            torch.set_num_threads(threads)
        params = np.asarray([generate(int(i), seed) for i in ids], dtype=np.float64)
        for offset in range(0, len(params), batch):
            current = params[offset : offset + batch]
            tick = time.perf_counter()
            result.append(rollout(current, seconds, weights, device))
            elapsed += time.perf_counter() - tick
    finally:
        if device == "cpu":
            torch.set_num_threads(old_threads)
    metrics = np.concatenate(result, 0)
    f = out / "cases.npz"
    np.savez_compressed(f, case_id=ids, inputs=params, metrics=metrics)
    run = {
        "config": opts,
        "rank": rank,
        "shards": shards,
        "cases": len(ids),
        "branches": len(ids) * len(BRANCHES),
        "device": device,
        "torch": str(torch.__version__),
        "kernel_s": round(elapsed, 6),
        "batch": batch,
        "cpu_threads": threads if device == "cpu" else None,
        "rollouts_per_s": round(len(ids) * len(BRANCHES) / elapsed, 2),
        "elapsed_s": round(time.perf_counter() - start, 6),
        "sha256": _digest(f),
    }
    _report(out / "shard.json", run)
    return run


def combine(paths):
    """Check schema, every seed-derived input and complete disjoint ID coverage."""
    cfg = expected = None
    ranks = set()
    info = []
    for folder in paths:
        folder = Path(folder)
        row = json.loads((folder / "shard.json").read_text())
        p = row["config"]
        if cfg is None:
            cfg = _config(p["count"], p["seconds"], p["seed"], p["model_sha256"])
            expected = row["shards"]
            if expected != len(paths):
                raise ValueError("Incomplete shard set")
            params = np.empty((p["count"], len(FIELDS)), dtype=np.float64)
            metrics = np.empty((p["count"], len(BRANCHES), len(METRICS)), dtype=np.float32)
        rank = row["rank"]
        if p != cfg or row["shards"] != expected or not 0 <= rank < expected or rank in ranks:
            raise ValueError("Incompatible shards or duplicate rank")
        ranks.add(rank)
        src = folder / "cases.npz"
        if row["sha256"] != _digest(src):
            raise ValueError("Shard checksum mismatch")
        ids = np.arange(rank, p["count"], expected, dtype=np.int64)
        target = np.asarray([generate(int(i), p["seed"]) for i in ids])
        with np.load(src, allow_pickle=False) as a:
            measured = a["metrics"]
            if (
                not np.array_equal(a["case_id"], ids)
                or not np.array_equal(target, a["inputs"])
                or measured.shape != (len(ids), len(BRANCHES), len(METRICS))
                or not np.isfinite(measured).all()
                or not np.array_equal((measured[:, :, :4] <= 0).any(-1), measured[:, :, 4] >= 0)
            ):
                raise ValueError("Incomplete, altered or invalid result rows")
            params[ids] = target
            metrics[ids] = measured
        info.append({k: v for k, v in row.items() if k != "config"})
    if not ranks:
        raise ValueError("No input shards")
    return cfg, params, metrics, sorted(info, key=lambda x: x["rank"])


def statistics(arr):
    """First contact only. A comparison after actor interpenetration is meaningless."""
    gap = arr[:, :, :4]
    overlap = gap <= 0
    flags = overlap.any(-1)
    summary = {}
    for j, name in enumerate(BRANCHES):
        summary[name] = {
            "any_overlap": int(flags[:, j].sum()),
            "ego_overlap": int(overlap[:, j, :2].any(-1).sum()),
            "rear_ego": int(overlap[:, j, 0].sum()),
            "ego_lead": int(overlap[:, j, 1].sum()),
            "traffic_only": int((flags[:, j] & ~overlap[:, j, :2].any(-1)).sum()),
            "median_min_ego_gap_m": round(float(np.median(gap[:, j, :2].min(-1))), 4),
        }
    for j in [1, 2]:
        clear = ~flags[:, 0] & ~flags[:, j]
        summary[BRANCHES[j]]["paired_vs_learned"] = {
            "overlap_only_in_learned": int((flags[:, 0] & ~flags[:, j]).sum()),
            "overlap_only_in_variant": int((~flags[:, 0] & flags[:, j]).sum()),
            "both_clear": int(clear.sum()),
            "mean_abs_rear_travel_delta_m_when_both_clear": (
                round(float(np.mean(abs(arr[clear, 0, 7] - arr[clear, j, 7]))), 4)
                if clear.any()
                else None
            ),
        }
    return summary


def mine(arr, limit):
    """Deterministic prioritization across distinct failure and disagreement modes."""
    if limit < 0 or limit > 200:
        raise ValueError("Choose at most 200 queues to promote")
    result = {}
    hit = arr[:, :, 4] >= 0
    gaps = arr[:, 0, :4]
    worst = gaps.min(-1)

    def select(reason, eligible, key):
        ids = np.flatnonzero(eligible)
        # numpy argmin breaks ties using the lowest global ID
        if ids.size:
            i = int(ids[np.argmin(key[ids])])
            result.setdefault(i, reason)

    select("lower cruise changed overlap", hit[:, 0] != hit[:, 1], arr[:, 0, 4])
    select("learning changed overlap", hit[:, 0] != hit[:, 2], arr[:, 0, 4])
    select("early frontal overlap", gaps[:, 1] <= 0, arr[:, 0, 4])
    select("early rear overlap", gaps[:, 0] <= 0, arr[:, 0, 4])
    select("background overlap", (gaps[:, 2:] <= 0).any(-1), arr[:, 0, 4])
    select("smallest positive clearance", ~hit.any(-1), worst)
    select("clear reference", ~hit.any(-1), -worst)
    for i in np.argsort(worst, kind="stable")[:limit]:
        result.setdefault(int(i), "low clearance")
    return list(result.items())[:limit]


def _full(job):
    case_id, branch, tile, params, seed, seconds, weights, path = job
    from .validation import Score

    sim = vehicle_world(tile, params, branch, seed, weights)
    score = Score()
    scans = hashlib.sha256()
    count = 0
    stopped = None
    observed = []
    applied = 0
    with (
        Path(path).open("xb") as file,
        gzip.GzipFile(filename="", mode="wb", fileobj=file, mtime=0) as stream,
    ):
        for _ in range(round(seconds * 60)):
            cmd = sim.control()
            state = sim.state()
            if sim.tick % sim.scan_period == 0:
                raw = sim.last_scan.points.tobytes()
                state["scan_sha256"] = hashlib.sha256(raw).hexdigest()
                scans.update(raw)
                count += 1
            if sim.tick % 12 == 0:
                applied += sum(
                    abs(getattr(a, "correction", 0)) > 0.00001 for a in sim.traffic.world.agents
                )
            score.observe(
                sim.vehicle.pose,
                sim.actors,
                sim.signal,
                sim.plan.reason,
                cmd.speed,
                sim.near,
                sim.imu.accel,
                sim.contacts,
            )
            stream.write(
                (json.dumps(state, separators=(",", ":"), allow_nan=False) + "\n").encode()
            )
            if sim.finished or "contact" in score.issues or "actor_overlap" in score.issues:
                stopped = sim.finished or "overlap"
                observed = list(sim.contacts)
                break
            sim.advance()
    return score.summary(
        {
            "id": case_id,
            "branch": branch,
            "contact_labels": observed,
            "trace": Path(path).name,
            "trace_sha256": _digest(path),
            "scan_sha256": scans.hexdigest(),
            "scans": count,
            "learned_updates": int(applied),
            "end": stopped or "duration",
        }
    )


def promote(cfg, params, metrics, selected, tile, weights, out, workers):
    tasks = []
    selection = []
    for i, why in selected:
        inputs = params[i].tolist()
        init = scene(inputs, BRANCHES[0], cfg["seed"])
        filename = f"scene-{i}.json"
        _report(out / filename, init["traffic"])
        selection.append(
            {
                "id": i,
                "reason": why,
                "scene": filename,
                "inputs": dict(zip(FIELDS, inputs, strict=True)),
                "screen": {
                    name: dict(zip(METRICS, metrics[i, j].tolist(), strict=True))
                    for j, name in enumerate(BRANCHES)
                },
            }
        )
        tasks.extend(
            [
                (
                    i,
                    b,
                    tile,
                    inputs,
                    cfg["seed"],
                    cfg["seconds"],
                    weights,
                    out / f"{i}-{b}.jsonl.gz",
                )
                for b in BRANCHES
            ]
        )
    if workers < 1 or workers > 16:
        raise ValueError("Expected 1–16 confirmation workers")
    if workers == 1 or not tasks:
        return selection, [_full(t) for t in tasks]
    with ProcessPoolExecutor(max_workers=min(workers, len(tasks))) as pool:
        return selection, list(pool.map(_full, tasks))


def summarize(
    *,
    shards,
    out,
    tile=Path("ring-road"),
    model=MODEL,
    limit=0,
    workers=1,
    only=None,
    baseline=None,
):
    cfg, params, metrics, parts = combine(shards)
    weights, model_hash = load_model(model)
    if model_hash != cfg["model_sha256"]:
        raise ValueError("Shards and confirmation need the same model")
    if only is not None and not 0 <= only < len(params):
        raise ValueError("Invalid case ID")
    selected = mine(metrics, limit) if only is None else [(only, "explicit replay")]
    previous = None
    if baseline is not None:
        previous = json.loads((Path(baseline) / "summary.json").read_text())
        if previous["config"] != cfg:
            raise ValueError("Incompatible baseline")
        old = {row["id"] for row in previous["selection"]}
        selected += [(i, "paired baseline") for i in sorted(old - set(dict(selected)))]
    out = _folder(out)
    screen_flags = {
        name: np.flatnonzero(metrics[:, i, 4] >= 0).tolist() for i, name in enumerate(BRANCHES)
    }
    selection, confirmed = promote(cfg, params, metrics, selected, tile, weights, out, workers)
    regressions = []
    if previous:
        for name, rows in screen_flags.items():
            extra = set(rows) - set(previous["flagged_ids"][name])
            regressions.extend({"stage": "screen", "branch": name, "id": i} for i in sorted(extra))
        current = {(r["id"], r["branch"]): r for r in confirmed}
        for r in previous["confirmed"]:
            extra = set(current[r["id"], r["branch"]]["issues"]) - set(r["issues"])
            if extra:
                regressions.append(
                    {"stage": "tile", "branch": r["branch"], "id": r["id"], "issues": sorted(extra)}
                )
    result = {
        "config": cfg,
        "parts": parts,
        "rollouts": len(metrics) * len(BRANCHES),
        "screen": statistics(metrics),
        "flagged_ids": screen_flags,
        "selection": selection,
        "confirmed": confirmed,
        "regressions": regressions,
        "matched_baseline": baseline is not None,
    }
    _report(out / "summary.json", result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    train = commands.add_parser("fit", help="Refit the aggregate pair-spacing model")
    train.add_argument("log", type=Path)
    train.add_argument("--out", required=True, type=Path)
    run = commands.add_parser("run", help="Run one accelerated shard of a campaign")
    for option, default in zip(
        ("count", "seed", "shards", "rank", "batch", "threads"),
        (4096, 12, 1, 0, 8192, 1),
        strict=True,
    ):
        run.add_argument("--" + option, default=default, type=int)
    run.add_argument("--seconds", type=float, default=8.0)
    run.add_argument("--device", choices=("auto", "cpu", "cuda", "mps"), default="auto")
    merge = commands.add_parser("combine", help="Validate all shards and run matched confirmations")
    merge.add_argument("shards", nargs="+", type=Path)
    merge.add_argument("--tile", type=Path, default=Path("ring-road"))
    merge.add_argument(
        "--limit", type=int, default=0, help="Promote at most this many mined queues"
    )
    merge.add_argument("--only", type=int, help="Promote a chosen global ID instead")
    merge.add_argument("--workers", type=int, default=1)
    merge.add_argument(
        "--baseline", type=Path, help="Fail on new findings against this combined report"
    )
    merge.add_argument("--strict", action="store_true", help="Fail on any full-run finding")
    for p in (run, merge):
        p.add_argument("--out", type=Path, required=True)
        p.add_argument("--model", type=Path, default=MODEL)
    opts = vars(parser.parse_args())
    action = opts.pop("command")
    try:
        if action == "fit":
            _report(opts["out"], fit(opts["log"]))
            return 0
        if action == "run":
            print(json.dumps(run_shard(**opts), indent=2))
            return 0
        strict = opts.pop("strict")
        result = summarize(**opts)
        print(json.dumps({k: result[k] for k in ("rollouts", "screen", "regressions")}, indent=2))
        if strict and not result["confirmed"]:
            raise ValueError("--strict needs --only, --limit or prior confirmation cases")
        any_issue = any(r["issues"] for r in result["confirmed"])
        return int(bool(result["regressions"] or (strict and any_issue)))
    except (ValueError, KeyError, OSError, ImportError, RuntimeError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
