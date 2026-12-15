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
"""Exploratory motion-only selection for the stationary start of May 30 Part 0."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from .evidence_transfer import METHODS, metrics, score

PART0 = "b83b4541b763ecb396a15ba356503ea69084ecb3dfbed8f04f2279d23e58caad"
SECONDS = 39


def select(trajectory, axis):
    """Select before opening any scans. Score only motion and distance to the map axis."""
    time, xy = trajectory[:, 0], trajectory[:, 1:3]
    if (
        not np.isfinite(xy).all()
        or not np.isfinite(time).all()
        or not np.isfinite(axis).all()
        or not np.all(np.diff(time) > 0)
        or time[0] > 41
        or time[-1] < 41 + SECONDS
    ):
        raise ValueError("Insufficient independent trajectory")
    seconds = np.arange(41, int(time[-1]) + 1)
    pose = np.column_stack([np.interp(seconds, time, v) for v in xy.T])
    moving = np.linalg.norm(np.diff(pose, axis=0), axis=1) >= 1.0
    near = np.array([np.min(np.sum((axis - p) ** 2, axis=1)) <= 8**2 for p in pose])
    # Exclude seconds crossing a gap >250 ms or outside the road corridor at either end.
    gaps = time[1:] - time[:-1] > 0.25
    covered = np.array(
        [not np.any(gaps & (time[:-1] < s + 1) & (time[1:] > s)) for s in seconds[:-1]]
    )
    counts = np.convolve(moving & near[:-1] & near[1:] & covered, np.ones(SECONDS, int), "valid")
    i = int(np.argmax(counts))
    if counts[i] < 15:
        raise ValueError("Too little near-road motion for an exploratory clip")
    return {
        "source_sha256": PART0,
        "offset_s": int(seconds[i]),
        "duration_s": SECONDS,
        "moving_near_road_s": int(counts[i]),
        "tested_intervals": len(counts),
    }


def select_cache(cache):
    with np.load(cache, allow_pickle=False) as d:
        if json.loads(str(d["metadata"]))["sha256"] != PART0:
            raise ValueError("Wrong pose cache")
        return select(d["trajectory"], d["axis"])


def measure(file, private, model, tile, selection, out):
    from .evidence_data import extract

    plan = json.loads(selection.read_text())
    offset = plan["offset_s"]
    if (
        plan["source_sha256"] != PART0
        or plan["duration_s"] != SECONDS
        or type(offset) is not int
        or offset < 41
        or not 15 <= plan["moving_near_road_s"] <= SECONDS
    ):
        raise ValueError("Invalid selection")
    if private.exists() or out.exists():
        raise ValueError("Use a fresh private directory and output file")
    extract(file, private, "other", offset_s=offset)
    score(tile, model, private, 0, PART0, private / "motion.json", offset_s=offset)
    d = json.loads((private / "motion.json").read_text())
    d["selection"] = plan
    with out.open("x") as stream:
        json.dump(d, stream, separators=(",", ":"), allow_nan=False)
    group = d["groups"]["all"]
    print(group["anchors"], "anchors")
    print({k: round(float(metrics(group, k)["pooled_f1"]), 4) for k in METHODS})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(required=True)
    p = commands.add_parser("select")
    p.add_argument("cache", type=Path)
    p.set_defaults(fn=lambda cache: print(json.dumps(select_cache(cache), indent=2)))
    p = commands.add_parser("score")
    for arg in ("file", "private", "model", "tile", "selection", "out"):
        p.add_argument(arg, type=Path)
    p.set_defaults(fn=measure)
    args = vars(parser.parse_args())
    args.pop("fn")(**args)
