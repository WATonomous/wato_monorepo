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
"""Metric registration, scan alignment, measured surface and Gaussian seeding."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation, Slerp

from .terrain import fit_terrain


def similarity(a, b):
    """Proper rotation even for near-planar trajectories."""
    ac, bc = a.mean(0), b.mean(0)
    u, s, v = np.linalg.svd((b - bc).T @ (a - ac))
    c = np.diag([1, 1, np.sign(np.linalg.det(u @ v))])
    rot = u @ c @ v
    denom = np.sum((a - ac) ** 2)
    if denom < 1e-7:
        raise ValueError("Stationary sequence")
    scale = np.trace(np.diag(s) @ c) / denom
    return scale, rot, bc - rot @ ac * scale


def align(root):
    import pycolmap as pc

    reconstruction = pc.Reconstruction(root / "sparse/0")
    frames = json.loads((root / "capture.json").read_text())
    poses = []
    rows = []
    for f in frames:
        im = reconstruction.find_image_with_name(f["name"])
        if im is None or not im.has_pose:
            continue
        m = np.eye(4)
        m[:3] = im.cam_from_world().inverse().matrix()
        poses.append(m)
        rows.append(f)
    poses = np.stack(poses)
    ts = np.array([f["t"] for f in rows])
    front = np.array([f["name"].startswith("nn/") for f in rows])
    if front.sum() < 12:
        raise ValueError("Too few registered front views")
    initial = np.array([r["c2w"] for r in rows])
    ids = front & (ts > ts.min() + 0.13 * np.ptp(ts)) & (ts < ts.max() - 0.05 * np.ptp(ts))
    # Camera centres define scale. SfM replaces noisy individual poses.
    scale, rot, t = similarity(poses[ids, :3, 3], initial[ids, :3, 3])
    poses[:, :3, :3] = rot @ poses[:, :3, :3]
    poses[:, :3, 3] = poses[:, :3, 3] @ rot.T * scale + t
    xyz = np.stack([point.xyz for point in reconstruction.points3D.values()]) @ rot.T * scale + t
    print(reconstruction.summary(), flush=True)
    return rows, ts, front, poses, xyz


def register_lidar(root, ts, front, poses, lag=-0.025):
    """Recover raw returns in the body frame, then follow the visual trajectory.

    Corrections are EVE estimates for this recording only. The common odometry
    delay cancels between visual and LiDAR sensors. lag is centre minus stamp.
    """
    lidar = np.load(root / "lidar.npz")
    scans = np.split(lidar["points"], np.cumsum(lidar["counts"])[:-1])
    times = lidar["times"] + lag
    ref = poses[front]
    t = ts[front]
    cam_base = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    cam_corrected = (
        Rotation.from_rotvec([0.195, 2.631, -0.935], degrees=True).as_matrix() @ cam_base
    )
    correction = Rotation.from_rotvec([0.0, -0.235, 1.14], degrees=True).as_matrix()
    world_from_body = Slerp(t, Rotation.from_matrix(ref[:, :3, :3] @ cam_corrected.T))(
        np.clip(times, t.min(), t.max())
    ).as_matrix()
    centers = np.stack([np.interp(times, t, x) for x in ref[:, :3, 3].T], 1)
    origin = centers - world_from_body @ np.array([0.241, 0, 1.977])
    merged = []
    for q, m, R, p in zip(scans, lidar["poses"], world_from_body, origin, strict=True):
        local = (q - m[:3, 3]) @ m[:3, :3]
        merged.append(
            ((local @ correction.T + np.array([-0.052, 0.023, 0.073])) @ R.T + p).astype("f4")
        )
    return np.vstack(merged), origin, lidar["times"]


def within(P, path):
    return P[:, 1] - np.interp(P[:, 0], path[:, 0], path[:, 1])


def seeds(raw, terrain, path, features, rng):
    # The fine, flattened kernels keep the road from turning into a cloud of spheres.
    arrays = []

    def add(pts, sc, kind):
        arrays.append(
            (pts, np.broadcast_to(sc, pts.shape).copy(), np.full(len(pts), kind, np.uint8))
        )

    for width, lower, upper in ((0.068, 0, 6.5), (0.155, 6.5, 14)):
        x, y = np.mgrid[1.0 : path[-1, 0] + 11 : width, -upper:upper:width]
        xy = np.c_[x.ravel(), y.ravel()]
        xy = xy[abs(xy[:, 1]) >= lower]
        xy[:, 1] += np.interp(xy[:, 0], path[:, 0], path[:, 1])
        xy += rng.uniform(-0.22, 0.22, xy.shape) * width
        z = terrain.height(*xy.T)
        good = np.isfinite(z)
        add(np.column_stack([xy[good], z[good]]), [width * 0.74, width * 0.74, 0.013], 0)
    # Vertical surfaces and objects. Background foliage is coarser than nearby returns.
    raw = raw[
        (raw[:, 0] > 0) & (raw[:, 0] < path[-1, 0] + 55) & (abs(raw[:, 1]) < 55) & (raw[:, 2] < 30)
    ]
    h = terrain.height(*raw[:, :2].T)
    raw = raw[~np.isfinite(h) | (raw[:, 2] > h + 0.24)]
    for mask, spacing, limit in [
        (abs(within(raw, path)) < 14, 0.142, 95000),
        (abs(within(raw, path)) >= 14, 0.32, 85000),
    ]:
        p = raw[mask]
        key = (p / spacing).round().astype("i4")
        ids = np.unique((key[:, 0] * 2048 + key[:, 1]) * 1024 + key[:, 2], return_index=True)[1]
        if len(ids) > limit:
            ids = rng.choice(ids, limit, replace=False)
        add(p[ids], spacing * 0.70, 1)
    f = features[
        (features[:, 0] > 1) & (features[:, 0] < path[-1, 0] + 120) & (np.abs(features[:, 1]) < 95)
    ]
    dist = np.abs(within(f, path))
    sm = np.clip(dist * 0.006, 0.035, 0.6)
    add(f, sm[:, None], 2)
    # Far-field shell supplies distant colour, never collision geometry.
    a, b = np.mgrid[-1.85:1.55:0.0065, -0.09:0.61:0.0065]
    v = np.column_stack([np.cos(a.ravel()), np.sin(a.ravel()), np.tan(b.ravel())])
    add(v * 215 + [66.0, 5.0, 2.0], 1.58, 3)
    return [np.concatenate(x) for x in zip(*arrays, strict=True)]


def build(root, tile, width=960):
    import cv2

    cv2.setNumThreads(2)
    rng = np.random.default_rng(7)
    tile.mkdir(exist_ok=True, parents=True)
    rows, t, front, poses, feat = align(root)
    cloud, path, times = register_lidar(root, t, front, poses)
    # Scale drift over a single pass biases chassis height by a few cm.
    # Estimate front-camera clearance from reconstructed road features.
    keep = (np.abs(within(feat, path)) < 1.45) & (feat[:, 0] > 2) & (feat[:, 0] < path[-1, 0] - 1)
    dz = feat[keep, 2] - np.interp(feat[keep, 0], path[:, 0], path[:, 2])
    ok = abs(dz) < 0.22
    if np.sum(ok) > 100:
        bias = np.polyfit(feat[keep, 0][ok], dz[ok], 2)
        path[:, 2] += np.polyval(bias, path[:, 0])
    path = gaussian_filter1d(path, 0.85, axis=0, mode="nearest")
    terrain = fit_terrain(cloud, path, margin=15.0)
    terrain.save(tile / "terrain.npz")
    np.savez(tile / "path.npz", points=path, times=times)
    print("Terrain", len(cloud), len(path), flush=True)
    xyz, scale, kind = seeds(cloud, terrain, path, feat, rng)
    xyz = xyz.astype("f4")
    print("Candidates", np.bincount(kind), flush=True)
    holdout = np.zeros(len(t), bool)
    holdout[np.flatnonzero(front)[13:-6:17]] = True
    names = []
    best = np.full(len(xyz), np.inf, dtype="f4")
    rgb = np.zeros((len(xyz), 3), dtype="u1")
    Ks = []
    order = np.argsort(xyz[:, 0])
    xyz, scale, kind = xyz[order], scale[order], kind[order]
    for i, (m, row) in enumerate(zip(poses, rows, strict=True)):
        name = "images/" + row["name"]
        names.append(name)
        data = cv2.imread(str(root / name))
        h, w = data.shape[:2]
        K = np.array(row["K"])
        dest = tile / name
        dest.parent.mkdir(exist_ok=True, parents=True)
        sz = (width, round(width * h / w))
        cv2.imwrite(
            str(dest),
            cv2.resize(data, sz, interpolation=cv2.INTER_AREA),
            [cv2.IMWRITE_JPEG_QUALITY, 94],
        )
        Ks.append(K * np.array([[width / w], [sz[1] / h], [1]]))
        if holdout[i]:
            continue
        # Nearest well-centred observation, avoiding the hood and adjacent sensors.
        pos = m[:3, 3]
        start = xyz[:, 0].searchsorted(pos[0] - 1)
        end = xyz[:, 0].searchsorted(pos[0] + 77)
        indices = np.r_[np.arange(start, end), np.flatnonzero(kind[end:] == 3) + end]
        local = (xyz[indices] - pos.astype("f4")) @ m[:3, :3].astype("f4")
        z = local[:, 2]
        valid = (z > 2.0) & (np.abs(local[:, 0]) < z * 0.653) & (np.abs(local[:, 1]) < z * 0.54)
        ids = indices[valid]
        a = local[valid] @ K.astype("f4").T
        u, v = np.rint(a[:, :2] / a[:, 2:]).astype("i4").T
        cost = a[:, 2] * (1.0 + 1.1 * ((u - w * 0.5) / w) ** 2)
        valid = (
            (u > 8)
            & (u < w - 8)
            & (v > 5)
            & (v < h * (0.921 if front[i] else 0.847))
            & (cost < best[ids])
        )
        take = ids[valid]
        best[take] = cost[valid]
        rgb[take] = data[v[valid], u[valid], ::-1]
    valid = np.isfinite(best)
    print("Initialised", np.bincount(kind[valid]), flush=True)
    np.savez(
        tile / "scene.npz",
        names=names,
        times=t,
        poses=poses,
        K=Ks,
        holdout=holdout,
        xyz=xyz[valid],
        scale=scale[valid].astype("f4"),
        rgb=rgb[valid],
        kind=kind[valid],
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("tile", type=Path)
    p.add_argument("--width", type=int, default=960)
    build(**vars(p.parse_args()))
