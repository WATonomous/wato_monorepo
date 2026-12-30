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
"""Register overlapping Gaussian scenes with shared camera images and render calibrated poses.

Camera matrices map OpenCV right/down/forward axes to the main EVE tile.
Each scene remains in its own training frame. The metric scale, proper rigid transform,
support path and holdout residuals describe its place in the common frame.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


def fit_pose_pairs(local, root):
    """Rigid alignment. Include camera axes to keep roll observable on straight paths."""
    local, root = (np.asarray(x, dtype=float) for x in (local, root))
    if local.shape != root.shape or local.ndim != 3 or local.shape[1:] != (4, 4) or len(local) < 10:
        raise ValueError("Need at least ten matching poses")
    if not np.isfinite(local).all() or not np.isfinite(root).all():
        raise ValueError("Non-finite pose")
    hold = np.arange(len(local)) % 5 == 0

    def landmarks(poses):
        c = poses[~hold, :3, 3]
        if np.linalg.norm(np.ptp(c, axis=0)) < 2:
            raise ValueError("Insufficient overlap baseline")
        axis = poses[~hold, :3, :3].transpose(0, 2, 1)
        return np.concatenate(
            (c[:, None, :], c[:, None, :] + axis * 2, c[:, None, :] - axis * 2), 1
        ).reshape(-1, 3)

    a, b = landmarks(local), landmarks(root)
    u, _, vt = np.linalg.svd((b - b.mean(0)).T @ (a - a.mean(0)))
    R = u @ np.diag([1.0, 1.0, np.sign(np.linalg.det(u @ vt))]) @ vt
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = b.mean(0) - R @ a.mean(0)
    est = M @ local[hold]
    rms = np.sqrt(np.mean(((est[:, :3, 3] - root[hold, :3, 3]) ** 2).sum(1)))
    turns = est[:, :3, :3] @ root[hold, :3, :3].transpose(0, 2, 1)
    angles = np.degrees(np.arccos(np.clip((np.trace(turns, axis1=1, axis2=2) - 1) / 2, -1.0, 1.0)))
    return M, {
        "shared": len(local),
        "held_out": int(hold.sum()),
        "centre_rmse_m": float(rms),
        "angle_p90_deg": float(np.percentile(angles, 90)),
    }


def _correspondences(scene, record):
    with np.load(Path(scene) / "scene.npz", allow_pickle=False) as d:
        table = {}
        for rel, m, t in zip(d["names"], d["poses"], d["times"], strict=True):
            image = Path(record) / rel
            key = (image.parent.name, hashlib.sha256(image.read_bytes()).digest())
            # Repeated identical exposures cannot establish a unique match.
            table[key] = None if key in table else (m, t)
    return {k: v for k, v in table.items() if v is not None}


def align(root_tile, root_capture, tile, capture):
    """Determine tile-to-root matrix from identical original JPEGs in two overlapping fits."""
    anchor = _correspondences(root_tile, root_capture)
    other = _correspondences(tile, capture)
    pairs = sorted(
        ((anchor[k], other[k]) for k in anchor.keys() & other.keys()), key=lambda r: r[0][1]
    )
    if len(pairs) < 10:
        raise ValueError("Need at least ten matching exposures")
    local = np.stack([pair[1][0] for pair in pairs])
    root = np.stack([pair[0][0] for pair in pairs])
    # Independent SfM fits carry a small scale bias. Fit scale to shared
    # camera baselines on the training subset, never to the check poses.
    from scipy.spatial.distance import pdist

    train = np.arange(len(pairs)) % 5 != 0
    baseline = pdist(local[train, :3, 3])
    actual = pdist(root[train, :3, 3])
    valid = baseline > 2.0
    if valid.sum() < 5:
        raise ValueError("Inadequate shared baseline")
    scale = float(np.median(actual[valid] / baseline[valid]))
    if not 0.9 <= scale <= 1.1:
        raise ValueError("Unexpected change in scene scale")
    local[:, :3, 3] *= scale
    M, metrics = fit_pose_pairs(local, root)
    metrics["metres_per_unit"] = scale
    delta = np.array([a[1] - b[1] for a, b in pairs])
    if np.ptp(delta) > 0.01:
        raise ValueError("Non-constant exposure time offset")
    return {"tile_to_root": M.tolist(), "time_offset_s": float(np.median(delta)), **metrics}


def transform_path(points, matrix):
    m = np.asarray(matrix, dtype=float)
    if (
        m.shape != (4, 4)
        or not np.isfinite(m).all()
        or not np.allclose(m[3], [0, 0, 0, 1])
        or not np.allclose(m[:3, :3].T @ m[:3, :3], np.eye(3), atol=1e-6)
        or not np.isclose(np.linalg.det(m[:3, :3]), 1.0)
    ):
        raise ValueError("Expected a proper metric rigid transform")
    return np.asarray(points) @ m[:3, :3].T + m[:3, 3]


def compose(parent, child):
    """Convert a neighbour-relative calibration into the root frame.

    Shared-image diagnostics refer to the direct child-to-parent fit. They
    do not measure absolute drift along the composed chain.
    """
    a = np.asarray(parent["tile_to_root"], float)
    b = np.array(child["tile_to_root"], dtype=float, copy=True)
    for m in (a, b):
        transform_path(np.zeros((1, 3)), m)
    base = float(parent.get("metres_per_unit", 1.0))
    ratio = float(child.get("metres_per_unit", 1.0))
    if not all(0.9 <= v <= 1.1 for v in (base, ratio, base * ratio)):
        raise ValueError("Excessive accumulated scale drift")
    b[:3, 3] *= base
    return {
        **child,
        "tile_to_root": (a @ b).tolist(),
        "metres_per_unit": base * ratio,
        "time_offset_s": parent["time_offset_s"] + child["time_offset_s"],
        "matched_to": parent["path"],
    }


class SceneSet:
    """Render forward observer views in calibrated overlapping windows.

    The nearer path wins away from overlaps. Across common track, blend by
    metres from each path endpoint. This observer does not generate ROS data.
    """

    def __init__(self, root, factory=None):
        root = Path(root)
        if factory is None:
            from .reality_view import LearnedScene

            factory = LearnedScene
        self.load = lru_cache(maxsize=2)(factory)
        manifest = json.loads((root / "scenes.json").read_text())
        if manifest["version"] != 1:
            raise ValueError("Unsupported scene set")
        self.tiles = []
        self.scales = []
        for tile in manifest["scenes"]:
            directory = (root / tile["path"]).resolve()
            if not directory.is_relative_to(root.resolve()):
                raise ValueError("Scene outside tile")
            m = np.asarray(tile["tile_to_root"])
            scale = float(tile.get("metres_per_unit", 1.0))
            if not 0.9 <= scale <= 1.1:
                raise ValueError("Invalid scene scale")
            self.scales.append(scale)
            with np.load(directory / "path.npz", allow_pickle=False) as data:
                points = transform_path(data["points"] * scale, m)
                times = data["times"] + tile["time_offset_s"]
            if len(points) < 3 or np.any(np.diff(times) <= 0):
                raise ValueError("Expected a time-ordered pose track")
            stations = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points[:, :2], axis=0), axis=1))]
            self.tiles.append(
                (
                    directory / "scene.ply",
                    np.linalg.inv(m),
                    cKDTree(points[:, :2]),
                    points,
                    stations,
                    times,
                )
            )
        if not self.tiles:
            raise ValueError("Empty scene set")

    def blend(self, camera):
        eye = camera[:2, 3]
        axis = camera[:2, 2]
        scores = []
        for i, (_, _, tree, path, stations, _) in enumerate(self.tiles):
            distance, idx = tree.query(eye)
            if distance >= 5.0:
                continue
            j = min(max(1, idx), len(path) - 2)
            v = path[j + 1, :2] - path[j - 1, :2]
            if v @ axis < 0.42 * np.linalg.norm(v):
                continue
            # Interpolate path station instead of stepping between scans.
            offset = float(v @ (eye - path[j, :2])) / max(np.linalg.norm(v), 1e-6)
            s = stations[j] + offset
            edge = min(s, stations[-1] - s)
            if edge < -0.5:
                continue
            score = np.clip((edge + 0.5) / 10, 0.001, 1.0)
            score = score * score * (3.0 - 2.0 * score) * np.exp(-0.15 * distance**2)
            scores.append((i, float(score)))
        total = sum(v for _, v in scores)
        if not total:
            raise ValueError("No forward Gaussian support at this pose")
        return [(i, w / total) for i, w in scores]

    def render(self, c2w, K, width, height):
        camera = np.asarray(c2w, dtype=float)
        layers = []
        for i, weight in self.blend(camera):
            cloud, to_local, *_ = self.tiles[i]
            view = to_local @ camera
            view[:3, 3] /= self.scales[i]
            rgb, a, z = self.load(cloud).render(view, K, width, height)
            z = z * self.scales[i]
            layers.append((weight * rgb, weight * a, weight * a[..., 0] * z))
        color, alpha, depth = (sum(x) for x in zip(*layers, strict=True))
        return color, alpha, depth / (alpha[..., 0] + 1.0e-8)


def trajectory(scene, fps):
    """Interpolate full three-dimensional body tracks in the master scene clock."""
    from scipy.ndimage import gaussian_filter1d

    from .reality_view import chase_pose

    low = min(t[0] for *_, t in scene.tiles) + 0.50
    high = max(t[-1] for *_, t in scene.tiles) - 0.55
    clock = np.arange(low, high, 1 / fps)
    weighted = np.zeros((len(clock), 3))
    mass = np.zeros(len(clock))
    for _, _, _, path, _, t in scene.tiles:
        inside = np.minimum(clock - t[0], t[-1] - clock)
        u = np.clip(inside, 0, 1)
        weights = u * u * (3 - 2 * u)
        mass += weights
        track = np.stack([np.interp(clock, t, col) for col in path.T], axis=1)
        weighted += track * weights[:, None]
    if not len(clock) or np.min(mass) <= 0:
        raise ValueError("Missing registered track between scene windows")
    path = gaussian_filter1d(weighted / mass[:, None], max(1, 0.13 * fps), axis=0, mode="nearest")
    d = np.gradient(path, axis=0)
    heading = gaussian_filter1d(
        np.unwrap(np.arctan2(d[:, 1], d[:, 0])), max(1, 0.35 * fps), mode="nearest"
    )
    return clock, [
        chase_pose(p, yaw, 3.2, -0.241, 1.977) for p, yaw in zip(path, heading, strict=True)
    ]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("root_tile", "root_capture", "tile", "capture"):
        p.add_argument(name, type=Path)
    print(json.dumps(align(**vars(p.parse_args())), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
