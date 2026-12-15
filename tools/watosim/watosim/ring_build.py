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
"""Fuse registered road-height evidence and remove transient roadside returns."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt, gaussian_filter, gaussian_filter1d, median_filter
from scipy.spatial import cKDTree

from .ring_capture import chunks
from .ring_network import EDGE, FILL, MAP, SCAN, TILE, RingNetwork, base_map
from .terrain import Terrain


def surface(xy, left, lateral):
    return xy[:, None, :] + left[:, None, :] * lateral[None, :, None]


def _stable(points, index, centers, times, cloud, scan):
    """Suppress fleeting elevated cells and cells that later rays pass through."""
    empty = np.empty((0, 3), np.float32), np.empty(0, np.int32)
    if not len(points):
        return (
            *empty,
            {"candidate_voxels": 0, "short_lived_or_sparse": 0, "free_space_conflicts": 0},
        )
    ijk = np.floor(points / EDGE).astype(np.int32)
    low = ijk.min(0)
    code = np.ravel_multi_index((ijk - low).T, ijk.max(0) - low + 1)
    order = np.lexsort((index, code))
    keys, frame = code[order], index[order]
    distinct = np.flatnonzero(np.r_[True, (keys[:-1] != keys[1:]) | (frame[:-1] != frame[1:])])
    unique = keys[distinct]
    start = np.flatnonzero(np.r_[True, unique[1:] != unique[:-1]])
    end = np.r_[start[1:], len(distinct)]
    n = end - start
    first, last = frame[distinct[start]], frame[distinct[end - 1]]
    baseline = np.linalg.norm(centers[last] - centers[first], axis=1)
    good = (n >= 4) & (times[last] - times[first] >= 0.65) & (baseline > 1.0)
    static = ((ijk[order[distinct[start[good]]]] + 0.5) * EDGE).astype(np.float32)
    hits = n[good].astype(np.int32)
    # An occluding object should prevent more distant returns along the
    # same ray. Use independent epochs and a sub-voxel line tolerance.
    contradictions = np.zeros(len(static), np.int32)
    if len(static):
        tree = cKDTree(static)
        last_time = -np.inf
        for f, t in enumerate(times):
            if t - last_time < 0.38:
                continue
            last_time = t
            origin = centers[f] + np.array([0.0, 0.0, 2.11])
            ids = np.asarray(tree.query_ball_point(origin, 24.0), dtype=np.int32)
            if not len(ids):
                continue
            a, b = np.searchsorted(scan, [f, f + 1])
            v = cloud[a:b] - origin
            ranges = np.linalg.norm(v, axis=1)
            valid = ranges > 1
            if not valid.any():
                continue
            samples = cKDTree(v[valid] / ranges[valid, None])
            delta = static[ids] - origin
            distance = np.linalg.norm(delta, axis=1)
            # Nearest measured beam. Misses are never counted as free.
            angular, beam = samples.query(delta / np.maximum(1.0e-6, distance[:, None]))
            clear = (angular * distance < 0.075) & (ranges[valid][beam] > distance + 0.60)
            contradictions[ids[clear]] += 1
    conflict = contradictions >= 3
    # Sparse singletons in the driving corridor often come from spray,
    # poor grazing angles or a briefly stationary walker. Require a
    # well-supported local surface within two cell widths.
    anchors = static[(~conflict) & (hits >= 10)]
    near = (
        (cKDTree(anchors).query(static)[0] <= 0.50) if len(anchors) else np.zeros(len(static), bool)
    )
    keep = (~conflict) & near
    return (
        static[keep],
        hits[keep],
        {
            "candidate_voxels": len(start),
            "short_lived_or_sparse": int((~good).sum()),
            "free_space_conflicts": int(conflict.sum()),
            "isolated": int((~near & ~conflict).sum()),
            "kept": int(keep.sum()),
        },
    )


def ground_observations(base, points, scan, centers, times):
    """Estimate a robust surface at measured cells and collect height-tested voxels."""
    xy, left, lateral = base["xy"], base["left"], base["lateral"]
    tree = cKDTree(xy)
    dist, k = tree.query(centers[:, :2])
    valid = dist < 7
    if valid.sum() < 10:
        raise ValueError("No drivable Ring Road overlap")
    stations, unique = np.unique(k[valid], return_index=True)
    if len(stations) < 15:
        raise ValueError("Need a moving path on Ring Road")
    nearest = (
        np.rint(
            np.interp(
                np.arange(len(xy)), stations, centers[valid][unique, 2] * 1000, period=len(xy)
            )
        )
        / 1000
    )
    supported = (
        distance_transform_edt(~np.isin(np.arange(len(xy) * 3) % len(xy), stations))[
            len(xy) : 2 * len(xy)
        ]
        < 14
    )
    cells, heights, upper = [], [], []
    for start in range(0, len(points), 250_000):
        p = points[start : start + 250_000]
        r, st = tree.query(p[:, :2])
        d = ((p[:, :2] - xy[st]) * left[st]).sum(1)
        offset = p[:, 2] - nearest[st]
        keep = supported[st] & (r < 12.0)
        # Reject overhead objects and under-floor returns before estimating
        # a percentile. Surface heights retain the sign of crossfall.
        g = keep & (abs(d) <= lateral[-1] + 0.12) & (abs(offset) < 0.5)
        col = np.rint((d[g] - lateral[0]) / (lateral[1] - lateral[0])).clip(0, len(lateral) - 1)
        cells.append(st[g] * len(lateral) + col.astype(np.int32))
        heights.append(p[g, 2])
        high = keep & (offset > 0.40) & (offset < 6.0)
        upper.append(np.flatnonzero(high) + start)
    code, z = np.concatenate(cells), np.concatenate(heights)
    order = np.lexsort((z, code))
    region, first, count = np.unique(code[order], return_index=True, return_counts=True)
    enough = count >= 12
    sampled = np.full((len(xy), len(lateral)), np.nan)
    sampled.flat[region[enough]] = z[order[first[enough] + count[enough] // 3]]
    # Use local robust agreement with other road samples to suppress cars
    # and biased returns near the verge.
    residual = sampled - nearest[:, None]
    smooth = median_filter(np.nan_to_num(residual), size=(5, 3), mode="nearest")
    sampled[np.abs(residual - smooth) > 0.16] = np.nan
    ids = np.concatenate(upper)
    static, hits, stats = _stable(points[ids], scan[ids], centers, times, points, scan)
    stats.update(
        {
            "surface_samples": int(np.isfinite(sampled).sum()),
            "elevated_returns": len(ids),
            "traversed_m": float(len(stations) * float(base["axis_length"]) / len(xy)),
        }
    )
    return sampled, static, hits, stats


def _profile(samples):
    """Estimate a periodic grade without fitting steps at vertical seams.

    On this half-metre grid, the curvature penalty has a characteristic
    scale of about four metres. Use robust weights on measurement residuals,
    then penalize slopes above 6.4 percent. This is a soft geometric prior,
    not an assertion about the actual highway grade.
    """
    from scipy import sparse
    from scipy.sparse.linalg import spsolve

    centre = np.median(samples, axis=1)
    n = len(centre)
    x = np.arange(n)
    delta = sparse.csr_matrix((np.ones(n), (x, (x + 1) % n)), shape=(n, n)) - sparse.eye(
        n, format="csr"
    )
    second = delta.T @ delta
    flat = 3000 * (second @ second)
    q = centre.copy()
    for _ in range(12):
        w = 0.1 + 0.9 / np.sqrt(1 + ((q - centre) / 0.16) ** 2)
        step = delta @ q
        slope = np.maximum(abs(step) - 0.032, 0)
        cost = 600.0 * slope / np.maximum(abs(step), 1.0e-5)
        result = spsolve(sparse.diags(w) + flat + delta.T @ sparse.diags(cost) @ delta, w * centre)
        q += 0.42 * (result - q)
    cross = gaussian_filter1d(
        np.clip(samples - centre[:, None], -0.13, 0.13), 4, axis=0, mode="wrap"
    )
    return q[:, None] + cross


def _vertical_offsets(observations, surface):
    """Transfer the common height profile onto an individual recorded swath."""
    good = np.isfinite(observations)
    weight = good.sum(1)
    err = np.where(good, surface - observations, 0).sum(1)

    # Smooth the bias over two metres and decay toward zero outside the
    # footprint so an unobserved connecting path gets no extrapolation.
    def smooth(x):
        return gaussian_filter1d(x.astype(float), 4.0, mode="wrap")

    return smooth(err) / np.maximum(smooth(weight), 0.2)


def complete(samples):
    """Estimate short holes by normalized convolution. Unsupported grades are a prior."""
    known = np.isfinite(samples)
    n = len(samples)
    if not known.any():
        return np.zeros_like(samples), np.zeros_like(samples, dtype=bool)

    def smooth(x):
        return gaussian_filter(x.astype(float), (2.2, 1.7), mode=("wrap", "nearest"))

    w = smooth(known)
    near = smooth(np.nan_to_num(samples)) / np.maximum(w, 1e-8)
    supported = (w > 0.08) | known
    rows = supported.any(1)
    local = (near * supported).sum(1) / np.maximum(1, supported.sum(1))
    centre = np.interp(np.arange(n), np.flatnonzero(rows), local[rows], period=n)
    grade = gaussian_filter1d(centre, 5, mode="wrap")
    z = np.where(supported, near, grade[:, None])
    # Blend along track at the edge of local coverage. Map-only cells
    # never acquire a measured label regardless of the extrapolated height.
    z = gaussian_filter(z, (1.1, 0.6), mode=("wrap", "nearest"))
    return _profile(z), supported & ~known


def _holdout(samples):
    row = np.arange(len(samples))[:, None]
    mask = (row // 4 % 5 == 2) & np.isfinite(samples)
    if not mask.any():
        return {}
    train = np.where(mask, np.nan, samples)
    pred, support = complete(train)
    error = np.abs(pred - samples)[mask & support]
    if not len(error):
        return {}
    return {
        "candidate": int(mask.sum()),
        "scored": len(error),
        "mae_m": float(error.mean()),
        "p90_m": float(np.percentile(error, 90)),
        "median_m": float(np.median(error)),
    }


def _unconfirmed(points, clouds, axis, surface, width):
    """Flag occupied road volume with support from just one source.

    Stops and slow traffic can defeat the short-term persistence test. Keep
    such cells available separately until a second recording corroborates
    their position. Two voxels allow for registration and quantization noise.
    """
    result = np.zeros(len(points), bool)
    if not len(points):
        return result
    distance, station = axis.query(points[:, :2])
    height = points[:, 2] - surface[station, surface.shape[1] // 2]
    road = (distance < width) & (height < 3.0)
    if not np.any(road):
        return result
    votes = np.zeros(int(road.sum()), np.int32)
    for cloud in clouds:
        if len(cloud):
            distance = cKDTree(cloud).query(points[road], distance_upper_bound=2 * EDGE)[0]
            votes += np.isfinite(distance)
    result[road] = votes < 2
    return result


def _anchor_order(captures, known):
    """Start from the measured tile, then take the best-supported overlap.

    Isolated clusters start with the largest measured footprint. Sample
    counts and identifiers make the sequence independent of input order.
    """
    remaining = list(captures)
    available = known.copy()

    def order(k):
        item = remaining[k]
        measured = np.isfinite(item[0])
        return (-int((measured & available).sum()), -int(measured.sum()), item[-1]["sha256"])

    while remaining:
        entry = remaining.pop(min(range(len(remaining)), key=order))
        available |= np.isfinite(entry[0])
        yield entry


def stitch(tile, captures):
    """A common UTM rigid transform per log, blended overlap, explicit source masks."""
    data = base_map(tile)
    grid = surface(data["xy"], data["left"], data["lateral"])
    terrain = Terrain.load(Path(tile) / "terrain.npz")
    scan_z = terrain.height(grid[:, :, 0], grid[:, :, 1], observed_only=True)
    # The separate broad terrain raster can extend beyond trained poses.
    # Limit the tile provenance label to the registered driving interval.
    with np.load(Path(tile) / "map.npz") as f:
        route = f["route"]
    inside = (
        (data["xy"][:, 0] >= route[0, 0])
        & (data["xy"][:, 0] <= route[-1, 0])
        & (abs(data["xy"][:, 1] - np.interp(data["xy"][:, 0], *route.T)) < 6)
    )
    scan_z[~inside] = np.nan
    known = np.isfinite(scan_z)
    source = known.astype(np.uint32)
    sums = np.nan_to_num(scan_z) * 3
    weights = known.astype(float) * 3
    metadata = []
    static = []
    supports = []
    measured = []
    for idx, (observed, obstacles, hits, stats, log) in enumerate(_anchor_order(captures, known)):
        if idx >= 31:
            raise ValueError("At most 31 MCAP sources per ring")
        if log["sha256"] in {a["sha256"] for a in metadata}:
            raise ValueError("Duplicate MCAP")
        stats = dict(stats)
        valid = np.isfinite(observed)
        overlap = valid & (weights > 0)
        adjustment = 0.0
        if overlap.sum() >= 100:
            dz = sums[overlap] / weights[overlap] - observed[overlap]
            adjustment = float(np.median(dz))
            # Limit mismatch at each physical seam, separately from the
            # accumulated datum change over a chain of several captures.
            count = [int((overlap & known).sum())] + [
                int((overlap & np.isfinite(v)).sum()) for v in measured
            ]
            parent = int(np.argmax(count))
            reference = metadata[parent - 1] if parent else None
            previous = reference["geometry"]["z_adjustment_m"] if parent else 0.0
            seam = adjustment - previous
            mad = float(np.median(abs(dz - adjustment)))
            if abs(seam) > 2.5 or abs(adjustment) > 4.0 or mad > 0.75:
                raise ValueError("Vertical mismatch in the overlap or registration chain")
            stats["overlap_median_abs_z_residual_m"] = mad
            stats["seam_shift_m"] = seam
            stats["dominant_reference"] = reference["sha256"] if parent else "terrain"
        stats["overlap_samples"] = int(overlap.sum())
        stats["z_adjustment_m"] = adjustment
        observed = observed.copy()
        obstacles = obstacles.copy()
        observed[valid] += adjustment
        measured.append(observed)
        obstacles[:, 2] += adjustment
        source[valid] |= np.uint32(1 << (idx + 1))
        sums[valid] += observed[valid]
        weights[valid] += 1
        static.append(obstacles)
        supports.append(hits)
        metadata.append({**log, "geometry": stats})
    samples = np.where(weights > 0, sums / np.maximum(weights, 1), np.nan)
    z, fill = complete(samples)
    evidence = np.where(known, TILE, np.where(weights > 0, SCAN, np.where(fill, FILL, MAP))).astype(
        np.uint8
    )
    shifts = []
    axis = cKDTree(data["xy"])
    for field, points, record in zip(measured, static, metadata, strict=True):
        correction = _vertical_offsets(field, z)
        if len(points):
            points[:, 2] += correction[axis.query(points[:, :2])[1]]
        shifts.append(correction)
        observed_shifts = abs(correction[np.isfinite(field).any(1)])
        if len(observed_shifts):
            record["geometry"].update(
                profile_shift_p90_m=float(np.percentile(observed_shifts, 90)),
                profile_shift_max_m=float(observed_shifts.max()),
            )
    obs = np.vstack(static) if static else np.empty((0, 3), np.float32)
    hits = np.concatenate(supports) if supports else np.empty(0, np.int32)
    if len(obs):
        # Re-quantize after vertical seam adjustment and merge coincident
        # cells across overlapping log segments.
        key = np.floor(obs / EDGE).astype(np.int32)
        unique, ids = np.unique(key, axis=0, return_inverse=True)
        hits = np.bincount(ids.ravel(), weights=hits).astype(np.int32)
        obs = ((unique + 0.5) * EDGE).astype(np.float32)
    unsure = _unconfirmed(obs, static, axis, z, data["lateral"][-1])
    data.update(
        version=np.array(1),
        evidence=evidence,
        source=source,
        z=z.astype("f4"),
        obstacles=obs[~unsure],
        obstacle_support=hits[~unsure],
        unconfirmed=obs[unsure],
        unconfirmed_support=hits[unsure],
        source_z_corrections=np.asarray(shifts, dtype="f4").reshape(len(shifts), len(z)),
    )
    network = RingNetwork(data)
    route = network.route
    chord = route.lengths
    grade = np.diff(np.r_[z[:, 8], z[:1, 8]]) / chord
    report = {
        "epsg": 32617,
        "raw_axis_m": float(data["raw_length"]),
        "through_axis_m": float(data["axis_length"]),
        "length_m": route.length,
        "stations": len(chord),
        "lane_width_m": network.width,
        "all_way_stop_lines": len(network.stops),
        "divider_lateral_nodes": len(network.lateral),
        "road_triangles": len(network.triangles()[1]),
        "obstacle_cells": int((~unsure).sum()),
        "unconfirmed_cells": int(unsure.sum()),
        "obstacle_edge_m": EDGE,
        "max_abs_grade": float(abs(grade).max()),
        "max_abs_lane_grade": float((abs(np.roll(z, -1, axis=0) - z) / chord[:, None]).max()),
        "coverage_m": {
            label: float(chord[evidence.max(1) == kind].sum())
            for kind, label in enumerate(["map_only", "short_fill", "extra_roof", "visual_tile"])
        },
        "cells": {
            label: int((evidence == kind).sum())
            for kind, label in enumerate(["map_only", "short_fill", "extra_roof", "visual_tile"])
        },
        "blocked_height_check": _holdout(samples),
        "recordings": metadata,
    }
    return data, report


def ingest(tile, path, cache=None, images=None, image_stride=1):
    """Bound live point storage to 800 sweeps and archive only compact evidence."""
    data = base_map(tile)
    archive = {}
    bins = []
    seen = total = raw = skipped = 0
    trajectory = []
    for p, s, c, t, n in chunks(path, tile, archive, images, image_stride):
        if np.any(np.diff(t) <= 0):
            raise ValueError("Require ordered scan stamps")
        total += len(p)
        seen += len(c)
        raw += n
        trajectory.append(np.column_stack((t, c)))
        if len(c) < 20 or np.linalg.norm(np.ptp(c[:, :2], axis=0)) < 7:
            skipped += len(c)
            continue
        try:
            bins.append(ground_observations(data, p, s, c, t))
        except ValueError as e:
            if str(e) not in ("No drivable Ring Road overlap", "Need a moving path on Ring Road"):
                raise
            skipped += len(c)
        del p, s
    if not bins:
        raise ValueError("No moving Ring Road intervals in this recording")
    archive["trajectory"] = np.vstack(trajectory)
    archive["metadata"].update(
        scans=seen,
        aligned_return_count=raw,
        filtered_return_count=total,
        scans_outside_moving_windows=skipped,
        windows=len(bins),
    )
    z, obs, hits, stats = zip(*bins, strict=True)
    values = np.stack(z)
    count = np.isfinite(values).sum(0)
    height = np.full(count.shape, np.nan)
    np.divide(np.nansum(values, axis=0), count, out=height, where=count > 0)
    report = {
        key: sum(s.get(key, 0) for s in stats)
        for key in (
            "candidate_voxels",
            "short_lived_or_sparse",
            "free_space_conflicts",
            "isolated",
            "kept",
            "elevated_returns",
        )
    }
    report["surface_samples"] = int((count > 0).sum())
    report["scan_track_m"] = float(
        np.linalg.norm(np.diff(archive["trajectory"][:, 1:3], axis=0), axis=1).sum()
    )
    result = (height, np.vstack(obs), np.concatenate(hits), report, archive["metadata"])
    if cache is not None:
        directory = Path(cache)
        directory.mkdir(parents=True, exist_ok=True)
        name = directory / (archive["metadata"]["sha256"] + ".ring.npz")
        if name.exists():
            raise ValueError(f"Already ingested {name.name}")
        part = name.with_suffix(".partial")
        archive["metadata"] = json.dumps(archive["metadata"], allow_nan=False)
        with part.open("wb") as f:
            np.savez_compressed(
                f,
                version=1,
                axis=data["xy"],
                z=height,
                obstacles=result[1],
                hits=result[2],
                quality=json.dumps(report, allow_nan=False),
                **archive,
            )
        part.replace(name)
    return result


def saved(tile, cache):
    xy = base_map(tile)["xy"]
    files = sorted(Path(cache).glob("*.ring.npz"))
    if not files:
        raise ValueError("No ingested Ring Road logs in cache")
    for f in files:
        with np.load(f, allow_pickle=False) as a:
            if int(a["version"]) != 1 or not np.allclose(a["axis"], xy, rtol=0, atol=1.0e-6):
                raise ValueError("Cache built with a different map registration")
            yield (
                a["z"],
                a["obstacles"],
                a["hits"],
                json.loads(a["quality"].item()),
                json.loads(a["metadata"].item()),
            )


def build_network(tile, paths, out, cache=None):
    from itertools import chain

    out = Path(out)
    out.mkdir(exist_ok=True, parents=True)
    if (out / "ring.npz").exists() or (out / "ring.json").exists():
        raise ValueError("Choose a fresh output directory")
    previous = saved(tile, cache) if cache is not None else ()
    data, report = stitch(tile, chain(previous, (ingest(tile, path) for path in paths)))
    np.savez_compressed(out / "ring.npz", **data)
    (out / "ring.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return report
