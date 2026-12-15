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
"""Find unobstructed time windows for additional forward observer reconstruction.

Read only a GNSS-aligned pose cache. Never modify existing scenes or launch training.
Station units are metres in the packaged circuit. Proposal clocks are relative to
the first roof sweep and must be checked again after extraction and registration.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d

from .ring_network import RingNetwork
from .survey_extension import _merge_intervals, coverage


def candidates(times, stations, lateral, xy, occupied, *, limit=8, min_metres=40.0):
    """Greedily reserve the longest useful uncovered stretch on each pass.

    Break at stops, reverse travel, large turn angles, the 0 m wrap and gaps.
    Leave a margin for small offsets between the MCAP and sweep clocks.
    """
    t, s, q, p = (np.asarray(a, dtype=float) for a in (times, stations, lateral, xy))
    if (
        not 0 < limit <= 64
        or not 20 <= min_metres <= 180
        or len(t) < 5
        or t.ndim != 1
        or np.any(np.diff(t) <= 0)
        or s.shape != t.shape
        or q.shape != t.shape
        or p.shape != (len(t), 2)
        or not np.isfinite(np.column_stack((t, s, q, p))).all()
    ):
        raise ValueError("Expected ordered time and finite projected poses")
    dt = float(np.median(np.diff(t)))
    if not 0.01 <= dt <= 0.25:
        raise ValueError("Unsupported source cadence")
    sigma = max(1, 0.25 / dt)
    smooth = gaussian_filter1d(p, sigma, axis=0)
    direction = np.gradient(smooth, t, axis=0)
    heading = np.unwrap(np.arctan2(direction[:, 1], direction[:, 0]))
    speed = np.gradient(gaussian_filter1d(s, sigma), t)
    safe = (np.abs(q) < 3.75) & (speed > 2.5) & (speed < 17.5) & (s >= 0)
    # Split cadence failures and wraparound even if the smoothed speed looks normal.
    jumps = (np.diff(t) > 0.27) | (np.abs(np.diff(s)) > 3)
    safe[1:] &= ~jumps
    safe[:-1] &= ~jumps
    stride = max(1, round(0.25 / dt))
    rows = []
    taken = _merge_intervals(occupied)
    for _ in range(limit):
        for lo, hi in taken:
            safe &= (s < lo - 1.0) | (s > hi + 1.0)
        borders = np.flatnonzero(np.diff(np.r_[False, safe, False]))
        best = None
        for a, b in borders.reshape(-1, 2):
            first = t.searchsorted(t[a] + 0.35)
            last = t.searchsorted(t[b - 1] - 0.35, side="right") - 1
            if last <= first or t[last] - t[first] < 5.0:
                continue
            for i in range(first, last, stride):
                j = min(last, t.searchsorted(t[i] + 20.0, side="right") - 1)
                if t[j] - t[i] < 5:
                    break
                # Support the forward-projective seed generator and retain
                # road margins at both sides of a curved fit.
                seq = s[i : j + 1] - s[i]
                turn = np.maximum.accumulate(heading[i : j + 1]) - np.minimum.accumulate(
                    heading[i : j + 1]
                )
                exceed = np.flatnonzero((seq > 185) | (turn > np.deg2rad(92)))
                if len(exceed):
                    j = i + int(exceed[0]) - 1
                span = s[j] - s[i]
                if t[j] - t[i] < 5 or span < min_metres:
                    continue
                if best is not None and span <= best[0]:
                    continue
                chord = np.linalg.norm(p[j] - p[i])
                if chord < span * 0.8:
                    continue
                best = span, i, j
        if best is None:
            break
        span, i, j = best
        interval = [float(s[i]), float(s[j])]
        rows.append(
            {
                "start_s": round(float(t[i]), 3),
                "duration_s": round(float(t[j] - t[i]), 3),
                "station_m": interval,
                "estimated_new_m": float(span),
                "max_lateral_m": float(abs(q[i : j + 1]).max()),
                "heading_span_deg": float(np.degrees(np.ptp(heading[i : j + 1]))),
            }
        )
        taken = _merge_intervals([*taken, interval])
    return rows


def directional_candidates(
    times, stations, lateral, xy, occupied, circuit_m, *, direction=1, limit=8, min_metres=40.0
):
    """Respect the camera's actual travel direction without reversing recorded time."""
    if (
        type(direction) is not int
        or direction not in (-1, 1)
        or not (np.isfinite(circuit_m) and circuit_m > 0)
    ):
        raise ValueError("Expected a positive circuit length and travel direction +1 or -1")
    axis = np.asarray(stations)
    if direction == -1:
        axis = circuit_m - axis
        occupied = [[circuit_m - b, circuit_m - a] for a, b in occupied]
    rows = candidates(times, axis, lateral, xy, occupied, limit=limit, min_metres=min_metres)
    for item in rows:
        item["direction"] = direction
        if direction == -1:
            a, b = item["station_m"]
            item["station_m"] = [float(circuit_m - b), float(circuit_m - a)]
    return rows


def plan(root, cache, *, limit=8, min_metres=40.0, direction=1):
    road = RingNetwork.load(root)
    current = coverage(root)
    with np.load(cache, allow_pickle=False) as data:
        centre = data["trajectory"]
        meta = json.loads(data["metadata"].item())
    positions = centre[:, 1:3]
    s, q = road.project(positions)
    proposals = directional_candidates(
        centre[:, 0],
        s,
        q,
        positions,
        current["intervals_m"],
        road.length,
        direction=direction,
        limit=limit,
        min_metres=min_metres,
    )
    return {
        "source_sha256": meta["sha256"],
        "epoch_ns": meta["epoch_ns"],
        "duration_s": meta["duration_s"],
        "reserved_m": current["intervals_m"],
        "direction": direction,
        "min_new_m": min_metres,
        "proposals": proposals,
        "status": "candidates_require_registration_and_render_checks"
        if proposals
        else "no_candidate",
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("cache", type=Path)
    p.add_argument("--limit", type=int, default=8)
    p.add_argument("--min-metres", type=float, default=40.0)
    p.add_argument(
        "--direction",
        type=int,
        choices=[-1, 1],
        default=1,
        help="+1 for increasing circuit stations, -1 for decreasing",
    )
    args = p.parse_args()
    print(json.dumps(plan(**vars(args)), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
