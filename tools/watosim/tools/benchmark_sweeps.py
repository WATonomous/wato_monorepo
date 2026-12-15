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
"""Reproduce the two-shard tensor campaign and compare it with a single CPU run."""

from __future__ import annotations

import argparse
import json
import platform
import tempfile
import time
from pathlib import Path

import numpy as np

from watosim.sweeps import _folder, _report, _set_device, combine, run_shard, summarize
from watosim.traffic_batch import BRANCHES, generate, load_model, rollout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--count", type=int, default=65536)
    parser.add_argument("--seed", type=int, default=491)
    parser.add_argument("--device", choices=("auto", "cuda", "mps", "cpu"), default="auto")
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--limit", type=int, default=6)
    parser.add_argument("--tile", type=Path, default=Path("ring-road"))
    args = parser.parse_args()
    dev = _set_device(args.device)
    out = _folder(args.out)
    shards = [out / f"rank-{i}" for i in range(2)]
    options = {"count": args.count, "seed": args.seed, "seconds": 8.0, "batch": 8192}
    # One unmeasured small kernel warm-up per device including synchronization.
    weights, _ = load_model()
    warmup = [generate(i, 0) for i in range(128)]
    rollout(warmup, 1.5, weights, "cpu")
    with tempfile.TemporaryDirectory() as temp:
        host = run_shard(out=temp, device="cpu", **options)
        print("Single CPU throughput", host["rollouts_per_s"], flush=True)
        _, inputs, reference, _ = combine([temp])
    rollout(warmup, 1.5, weights, dev)
    for rank, path in enumerate(shards):
        result = run_shard(out=path, device=dev, shards=len(shards), rank=rank, **options)
        print(dev, "rank", rank, "throughput", result["rollouts_per_s"], flush=True)
    _, merged, metrics, parts = combine(shards[::-1])
    np.testing.assert_array_equal(inputs, merged)
    mismatch = (reference[:, :, 4] >= 0) != (metrics[:, :, 4] >= 0)
    elapsed = sum(p["kernel_s"] for p in parts)
    errors = np.abs(metrics - reference)
    report = {
        "processor": platform.machine(),
        "device": dev,
        "queues": len(merged),
        "rollouts": len(BRANCHES) * len(merged),
        "cpu_one_shard": host,
        "device_sequential_rollout_s": elapsed,
        "device_sequential_shard_s": sum(p["elapsed_s"] for p in parts),
        "device_rollouts_per_s": round(len(BRANCHES) * len(merged) / elapsed, 2),
        "ratio_cpu_time_over_device_time": round(host["kernel_s"] / elapsed, 3),
        "overlap_flag_mismatches": int(mismatch.sum()),
        "per_metric_max_abs_difference": dict(
            zip(host["config"]["metrics"], errors.max((0, 1)).tolist(), strict=True)
        ),
    }
    print(json.dumps(report, indent=2), flush=True)
    start = time.perf_counter()
    result = summarize(
        shards=shards, out=out / "checks", tile=args.tile, workers=args.workers, limit=args.limit
    )
    report["combine_and_confirm_s"] = round(time.perf_counter() - start, 3)
    report["confirmed_runs"] = len(result["confirmed"])
    report["confirmed_contacts"] = sum("contact" in r["issues"] for r in result["confirmed"])
    _report(out / "benchmark.json", report)
    print(json.dumps(result["screen"], indent=2))
    return int(mismatch.any())


if __name__ == "__main__":
    raise SystemExit(main())
