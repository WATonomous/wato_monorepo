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
"""Check the geographic overlap of a private EVE recording with the road.

Only publish aggregate distances and projected circuit stations. Antenna positions
are an independent screening signal, never a substitute for registered geometry.
"""

import argparse
import json
from pathlib import Path

import numpy as np
from mcap.reader import make_reader
from scipy.spatial import cKDTree

from watosim.ring_network import base_map
from watosim.tile_map import TileMap, _fixes


def screen(xy, samples, times, radius=7.0):
    """Report station cells actually visited. Never fill gaps between fixes."""
    xy, samples, times = (np.asarray(v, dtype=float) for v in (xy, samples, times))
    if (
        xy.ndim != 2
        or len(xy) < 3
        or xy.shape[1] != 2
        or times.ndim != 1
        or len(times) < 2
        or samples.shape != (len(times), 2)
        or radius <= 0
        or not all(np.isfinite(v).all() for v in (xy, samples, times, np.asarray(radius)))
    ):
        raise ValueError("Expected a road and time-stamped planar receiver points")
    chord = np.linalg.norm(np.roll(xy, -1, axis=0) - xy, axis=1)
    if np.any(chord <= 0):
        raise ValueError("Repeated adjacent road points")
    station = np.r_[0.0, np.cumsum(chord)]
    t, index = np.unique(times, return_index=True)
    if len(t) < 2:
        raise ValueError("Need distinct timestamps")
    dist, road_index = cKDTree(xy).query(samples[index])
    mask = dist < radius
    seen = np.zeros(len(xy), dtype=bool)
    seen[road_index[mask]] = True
    edges = np.flatnonzero(np.diff(np.r_[False, seen, False])).reshape(-1, 2)
    return {
        "fixes": len(t),
        "receiver_span_s": float(t[-1] - t[0]),
        "longest_gap_s": float(np.diff(t).max()),
        "threshold_m": float(radius),
        "closest_sample_m": float(dist.min()),
        "nearby_fixes": int(mask.sum()),
        "visited_cells": int(seen.sum()),
        "visited_station_m": float(chord[seen].sum()),
        "station_intervals_m": [[float(station[i]), float(station[j])] for i, j in edges],
        "circuit_m": float(station[-1]),
    }


def evaluate(tile, recording):
    with recording.open("rb") as stream:
        summary = make_reader(stream).get_summary()
        if summary is None or summary.statistics is None:
            raise ValueError("Expected indexed MCAP")
        stats = summary.statistics
        duration = (stats.message_end_time - stats.message_start_time) * 1e-9
    time, antenna, _, _ = _fixes(recording, 0, duration + 1.0e-6)
    points = np.column_stack(TileMap(tile).from_utm(*antenna[:, :2].T))
    return {"duration_s": float(duration), **screen(base_map(tile)["xy"], points, time)}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tile", type=Path)
    parser.add_argument("recording", type=Path)
    args = parser.parse_args()
    print(json.dumps(evaluate(args.tile, args.recording), indent=2, allow_nan=False))
