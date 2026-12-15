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
"""Register two independently fitted observer tracks using their original sweep clocks.

This is useful where the overlap contains synchronized path estimates but the
parent's private SfM images are unavailable. Only modifies rig placement.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .ring_scenes import compose, transform_path


def load_track(folder, epoch_ns):
    with np.load(Path(folder) / "path.npz", allow_pickle=False) as data:
        points = data["points"].astype(float)
        t = data["times"]
    if (
        t.ndim != 1
        or points.shape != (len(t), 3)
        or len(t) < 25
        or np.any(np.diff(t) <= 0)
        or not np.isfinite(points).all()
        or not np.isfinite(t).all()
    ):
        raise ValueError("Expected a finite ordered sweep track")
    return points, np.rint(t * 1e9).astype(np.int64) + int(epoch_ns)


def _heading(points):
    """Estimate forward direction on a moving interval, in the local up convention."""
    chord = points[-1] - points[0]
    if np.linalg.norm(chord) < 5:
        raise ValueError("Inadequate shared motion")
    direction = np.linalg.svd(points - points.mean(0), full_matrices=False)[2][0]
    if direction @ chord < 0:
        direction = -direction
    yaw = np.arctan2(direction[1], direction[0])
    pitch = np.arctan2(-direction[2], np.linalg.norm(direction[:2]))
    return Rotation.from_euler("ZY", [yaw, pitch]).as_matrix()


def register(parent, child, parent_epoch_ns, child_epoch_ns):
    """Train a level-frame similarity on common instants. Keep both ends for QA."""
    a, ta = load_track(parent, parent_epoch_ns)
    b, tb = load_track(child, child_epoch_ns)
    j = np.searchsorted(tb, ta)
    j0, j1 = np.clip(j - 1, 0, len(tb) - 1), j.clip(max=len(tb) - 1)
    j = np.where(abs(tb[j0] - ta) < abs(tb[j1] - ta), j0, j1)
    # A matched beam timestamp may differ by a few ns from rounding an old path.
    common = abs(tb[j] - ta) <= 1000
    a, b, stamps = a[common], b[j[common]], ta[common]
    if len(a) < 25 or len(np.unique(j[common])) != len(a):
        raise ValueError("Insufficient coincident sweep timestamps")
    n = max(4, len(a) // 8)
    core = slice(n, -n)
    x, y = b[core], a[core]
    rotation = _heading(y) @ _heading(x).T
    dx, dy = x - x.mean(0), y - y.mean(0)
    scale = float(np.sum((dx @ rotation.T) * dy) / np.sum(dx * dx))
    if not 0.90 <= scale <= 1.10:
        raise ValueError("Unexpected track scale")
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = y.mean(0) - scale * rotation @ x.mean(0)
    fitted = transform_path(b * scale, matrix)
    test = np.r_[0:n, len(a) - n : len(a)]
    distances = np.linalg.norm(fitted[test] - a[test], axis=1)
    # Estimate heading only on the two withheld intervals, independent of the fit.
    turns = []
    for window in (slice(None, n), slice(-n, None)):
        u, v = (p[window][-1] - p[window][0] for p in (fitted, a))
        if min(np.linalg.norm(u), np.linalg.norm(v)) < 0.5:
            raise ValueError("Stationary check interval")
        turns.append(float(np.degrees(np.arctan2(np.linalg.norm(np.cross(u, v)), u @ v))))
    rms = float(np.sqrt(np.mean(distances**2)))
    if rms > 0.4 or max(turns) > 4:
        raise ValueError(f"Poor support at the seam, {rms:.3f} m RMS and {max(turns):.2f} degrees")
    return {
        "tile_to_root": matrix.tolist(),
        "metres_per_unit": scale,
        "time_offset_s": (child_epoch_ns - parent_epoch_ns) * 1.0e-9,
        "method": "coincident_sweep_centres",
        "shared": len(a),
        "held_out": len(distances),
        "centre_rmse_m": rms,
        "max_centre_error_m": float(distances.max()),
        "held_out_chord_angles_deg": turns,
        "overlap_duration_s": float(stamps[-1] - stamps[0]) * 1.0e-9,
        "overlap_baseline_m": float(np.linalg.norm(a[-1] - a[0])),
        "parent_epoch_ns": parent_epoch_ns,
        "child_epoch_ns": child_epoch_ns,
    }


def check_oblique(record, tile, renderer, span, width=640):
    """Compare unused side frames at interpolated poses within the extension only."""
    import cv2
    from scipy.spatial.transform import Slerp

    rows = json.loads((Path(record) / "capture.json").read_text())
    with np.load(Path(tile) / "scene.npz", allow_pickle=False) as data:
        names = data["names"]
        times = data["times"]
        poses = data["poses"]
    results = {}
    for side in ("ne", "nw"):
        sampled = np.char.startswith(names, "images/" + side + "/")
        overlap = times[sampled]
        transforms = poses[sampled]
        if len(overlap) < 2 or np.any(np.diff(overlap) <= 0):
            raise ValueError("Missing ordered side-camera poses")
        rotation = Slerp(overlap, Rotation.from_matrix(transforms[:, :3, :3]))
        withheld = []
        for row in rows:
            name = row["name"]
            t = row["t"]
            if not name.startswith(side + "/") or int(Path(name).stem) % 2:
                continue
            if f"images/{name}" in names:
                raise ValueError("An evaluation exposure was used to fit the scene")
            if not span[0] <= t <= span[1] or t <= overlap[0] or t >= overlap[-1]:
                continue
            i = np.searchsorted(overlap, t)
            if overlap[i] - overlap[i - 1] > 0.21:
                continue
            withheld.append(row)
        if not withheld:
            raise ValueError("No unused check exposures in extension")
        quality = []
        for j in np.linspace(0, len(withheld) - 1, min(20, len(withheld)), dtype=int):
            r = withheld[j]
            t = r["t"]
            height = round(width * r["height"] / r["width"])
            k = np.diag([width / r["width"], height / r["height"], 1.0]) @ r["K"]
            view = np.eye(4)
            view[:3, :3] = rotation(t).as_matrix()
            view[:3, 3] = [np.interp(t, overlap, axis) for axis in transforms[:, :3, 3].T]
            rgb, a, _ = renderer.render(view, k, width, height)
            frame = rgb.cpu().numpy() + (1.0 - a.cpu().numpy()) * np.array([0.49, 0.69, 0.91])
            raw = cv2.imread(str(Path(record) / "images" / r["name"]))
            if raw is None:
                raise ValueError("Missing source image")
            truth = (
                cv2.resize(raw, (width, height), interpolation=cv2.INTER_AREA)[:, :, ::-1] / 255.0
            )
            stop = int(0.84 * height)
            error = np.mean((truth[:stop] - np.clip(frame[:stop], 0, 1)) ** 2)
            quality.append(
                [
                    t,
                    float(-10 * np.log10(max(1.0e-12, error))),
                    float((a[:stop] > 0.5).float().mean()),
                ]
            )
        values = np.array(quality)
        results[side] = {
            "n": len(quality),
            "mean_psnr_db": float(values[:, 1].mean()),
            "minimum_psnr_db": float(values[:, 1].min()),
            "alpha_gt_half": float(values[:, 2].mean()),
            "time_psnr_coverage": quality,
        }
    return {"width": width, "span_s": list(span), "cameras": results}


def _motion_reference(times, reference, keep):
    """Recover camera axes from each split's positions and the calibrated EVE mount.

    The logged yaw can change by tens of degrees over one frame. Fit a local
    quadratic to the GNSS-corrected camera centres instead. Each held-out
    direction uses only other check positions and its own position. Roll is
    constrained by gravity. The tangent assumption requires forward travel.
    """
    # Camera-to-body calibration used by reality_tile.register_lidar.
    camera_base = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    mount = Rotation.from_rotvec([0.195, 2.631, -0.935], degrees=True).as_matrix() @ camera_base

    ref = reference.copy()
    if np.any(np.diff(times) <= 0):
        raise ValueError("Expected strictly increasing front exposure times")
    for split in (keep, ~keep):
        indices = np.flatnonzero(split)
        if len(indices) < 5:
            raise ValueError("Need five independent camera positions per split")
        for i in indices:
            dt = times[indices] - times[i]
            use = abs(dt) <= max(1.25, np.partition(abs(dt), 4)[4])
            t = dt[use]
            design = np.column_stack((np.ones_like(t), t, t * t))
            xyz = reference[indices[use], :3, 3]
            v = np.linalg.lstsq(design, xyz, rcond=None)[0][1]
            if np.hypot(*v[:2]) < 1.0:
                raise ValueError("Unreliable heading on a stationary segment")
            forward = v / np.linalg.norm(v)
            left = np.array([-v[1], v[0], 0.0]) / np.hypot(*v[:2])
            axes = np.column_stack((forward, left, np.cross(forward, left)))
            ref[i, :3, :3] = axes @ mount
    return ref


def register_cameras(
    poses_file, cache, epoch_ns, *, motion_axes=False, continuation=None, continuations=()
):
    """Fit a separate strip to the GNSS-aligned panorama poses from the ring cache."""
    from scipy.spatial.distance import pdist

    from .ring_scenes import fit_pose_pairs

    with np.load(cache, allow_pickle=False) as network:
        source = json.loads(network["metadata"].item())["sha256"]
        timestamped = {
            int(ns): m
            for ns, name, m in zip(
                network["camera_ns"], network["names"], network["camera_to_tile"], strict=True
            )
            if name.startswith("nn/")
        }
    with np.load(poses_file, allow_pickle=False) as scene:
        matches = [
            (t, m, timestamped[epoch_ns + round(t * 1.0e9)])
            for t, m, name in zip(scene["times"], scene["poses"], scene["names"], strict=True)
            if name.startswith("images/nn/") and epoch_ns + round(t * 1.0e9) in timestamped
        ]
        end = float(scene["times"].max())
    # Each relative calibration must be in the first window's frame. Across
    # overlaps, use the earlier observation of each exposure exactly once.
    additions = list(continuations)
    if continuation is not None:
        additions.insert(0, continuation)
    for second, alignment in additions:
        with np.load(second, allow_pickle=False) as scene:
            t = scene["times"] + alignment["time_offset_s"]
            poses = scene["poses"]
            poses[:, :3, 3] *= alignment["metres_per_unit"]
            matrix = np.asarray(alignment["tile_to_root"])
            transform_path(poses[:, :3, 3], matrix)
            poses = matrix @ poses
            if t.min() >= end or t.max() <= end:
                raise ValueError("Expected overlapping continuation")
            matches.extend(
                (stamp, m, timestamped[epoch_ns + round(stamp * 1.0e9)])
                for stamp, m, name in zip(t, poses, scene["names"], strict=True)
                if stamp > end
                and name.startswith("images/nn/")
                and epoch_ns + round(stamp * 1.0e9) in timestamped
            )
            end = float(t.max())
    if len(matches) < 20:
        raise ValueError("Insufficient matching panorama timestamps")
    times, x, y = map(np.stack, zip(*matches, strict=True))
    keep = np.arange(len(x)) % 5 != 0
    a = pdist(x[keep, :3, 3])
    b = pdist(y[keep, :3, 3])
    good = a > 20
    if good.sum() < 20:
        raise ValueError("Short camera baseline")
    factor = float(np.median(b[good] / a[good]))
    if not 0.9 <= factor <= 1.1:
        raise ValueError("Camera scale exceeds drift budget")
    x[:, :3, 3] *= factor
    if motion_axes:
        logged = y
        y = _motion_reference(times, y, keep)
    matrix, check = fit_pose_pairs(x, y)
    if motion_axes:
        r = (matrix @ x[~keep])[:, :3, :3] @ logged[~keep, :3, :3].transpose(0, 2, 1)
        check["logged_angle_p90_deg"] = float(
            np.percentile(Rotation.from_matrix(r).magnitude() * 180 / np.pi, 90)
        )
        check["reference_axes"] = "forward_motion_gravity_eve_mount"
    if check["centre_rmse_m"] > 0.85 or check["angle_p90_deg"] > 8:
        raise ValueError(f"Insufficient GNSS agreement: {check}")
    return {
        "path": ".",
        "method": "gnss_registered_camera_centres",
        "tile_to_root": matrix.tolist(),
        "time_offset_s": 0.0,
        "metres_per_unit": factor,
        "epoch_ns": epoch_ns,
        "source_sha256": source,
        "baseline_m": float(b.max()),
        "span_s": float(np.ptp(times)),
        **check,
    }


def lap_placements(folder, scene):
    """Place tiles on the metric lap independently of any accumulated observer drift."""
    entries = json.loads((Path(folder) / "scenes.json").read_text())["scenes"]
    for i, (row, (_, inverse, _, track, *_)) in enumerate(zip(entries, scene.tiles, strict=True)):
        scale = scene.scales[i]
        if "lap_registration" in row:
            local = transform_path(track, inverse) / scale
            fit = row["lap_registration"]
            scale = float(fit["metres_per_unit"])
            if not 0.90 <= scale <= 1.10:
                raise ValueError("Invalid lap registration scale")
            matrix = np.asarray(fit["tile_to_root"])
            track = transform_path(local * scale, matrix)
            inverse = np.linalg.inv(matrix)
        yield inverse, scale, track


def _merge_intervals(intervals):
    """Deduplicate support in overlaps, without bridging unobserved gaps."""
    result = []
    for lo, hi in sorted(intervals):
        if not np.isfinite([lo, hi]).all() or lo < 0 or hi <= lo:
            raise ValueError("Invalid support interval")
        if result and lo <= result[-1][1]:
            result[-1][1] = max(result[-1][1], float(hi))
        else:
            result.append([float(lo), float(hi)])
    return result


def coverage(root, fps=30):
    """Count unique station metres per direction and across all recorded paths.

    Endpoints describe the projection of each fitted track on the circuit.
    Visibility on any actual lap still depends on heading, pose and display fade.
    """
    from .ring_network import RingNetwork
    from .ring_scenes import SceneSet, trajectory
    from .survey import directed_strips

    road = RingNetwork.load(Path(root))
    intervals = []
    details = []
    for key, label, folder, direction in directed_strips(root):
        scene = SceneSet(folder)
        _, poses = trajectory(scene, fps)
        samples = np.asarray(poses)
        length = np.linalg.norm(np.diff(samples[:, :3, 3], axis=0), axis=1)
        tile_views = np.zeros(len(scene.tiles), dtype=int)
        for pose in poses:
            for tile, weight in scene.blend(pose):
                if weight > 0:
                    tile_views[tile] += 1
        windows = []
        for count, (_, _, points) in zip(tile_views, lap_placements(folder, scene), strict=True):
            s, q = road.project(points[:, :2])
            if not count or direction * (s[-1] - s[0]) <= 0 or np.max(abs(np.diff(s))) > 3:
                raise ValueError(f"Unverified station range in {key}")
            span = sorted((float(s[0]), float(s[-1])))
            intervals.append(span)
            windows.append(
                {
                    "station_m": span,
                    "frames": int(count),
                    "max_lateral_offset_m": float(np.max(abs(q))),
                }
            )
        details.append(
            {
                "key": key,
                "label": label,
                "direction": direction,
                "frames": len(poses),
                "camera_track_m": float(length.sum()),
                "windows": windows,
            }
        )
    union = _merge_intervals(intervals)
    support = sum(b - a for a, b in union)
    by_direction = {}
    for direction, name in [(1, "increasing"), (-1, "decreasing")]:
        selected = [item for item in details if item["direction"] == direction]
        runs = [w["station_m"] for item in selected for w in item["windows"]]
        ranges = _merge_intervals(runs)
        span = sum(b - a for a, b in ranges)
        by_direction[name] = {
            "intervals_m": ranges,
            "station_span_m": span,
            "station_fraction": span / float(road.length),
            "camera_track_sum_m": sum(item["camera_track_m"] for item in selected),
            "windows": len(runs),
        }
    return {
        "fps": fps,
        "circuit_m": float(road.length),
        "intervals_m": union,
        "station_span_m": support,
        "station_fraction": support / float(road.length),
        "camera_track_sum_m": sum(q["camera_track_m"] for q in details),
        "windows": len(intervals),
        "sections": details,
        "by_direction": by_direction,
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("parent")
    p.add_argument("child")
    p.add_argument("parent_epoch_ns", type=int)
    p.add_argument("child_epoch_ns", type=int)
    args = p.parse_args()
    scenes = json.loads((args.root / "scenes.json").read_text())["scenes"]
    anchor = next(s for s in scenes if s["path"] == args.parent)
    entry = register(
        args.root / args.parent, args.root / args.child, args.parent_epoch_ns, args.child_epoch_ns
    )
    print(json.dumps(compose(anchor, dict(entry, path=args.child)), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
