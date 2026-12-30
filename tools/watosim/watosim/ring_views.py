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
"""Stage additional registered camera windows for watosim.reality_train.

Input is a compact Ring Road cache and its original, separately retained
rectified JPEGs. Output is a new training directory, never a replacement
for a validated reconstruction.
"""

from __future__ import annotations

import argparse
import json
import re
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from .ring_network import SCAN, RingNetwork


def _seeds(network, poses, random):
    """Place flattened road kernels only where height evidence exists."""
    distance = cKDTree(poses[:, :2, 3])
    near, _ = distance.query(network.xy)
    good = (near < 55) & (network.evidence.max(1) >= SCAN)
    if good.sum() < 16:
        raise ValueError("No measured road in window")
    # A narrow metric strip plus static returns and a distant hemisphere.
    s = (
        network.route.s[:-1][good, None]
        + network.route.lengths[good, None] * np.arange(5)[None, :] / 5.0
    ).ravel()
    d = np.linspace(-network.width, network.width, 77)
    s, d = np.broadcast_arrays(s[:, None], d)
    roads = network.sample(s, d).reshape(-1, 3)
    road_scale = np.tile([0.078, 0.078, 0.018], (len(roads), 1))
    elev = network.obstacles[distance.query(network.obstacles[:, :2])[0] < 58]
    # Explicit appearance-only background. It is never exported to range sensors.
    shell_vectors = random.normal(size=(85000, 3))
    shell_vectors[:, 2] = np.abs(shell_vectors[:, 2]) - 0.13
    shell_vectors /= np.linalg.norm(shell_vectors, axis=1, keepdims=True)
    shell = poses[:, :3, 3].mean(axis=0) + shell_vectors * 155.0
    xyz = np.concatenate((roads, elev, shell)).astype("f4")
    size = np.vstack([road_scale, np.full(elev.shape, 0.17), np.full(shell.shape, 1.35)]).astype(
        "f4"
    )
    kind = np.repeat(np.array([0, 1, 3], dtype=np.uint8), [len(roads), len(elev), len(shell)])
    return xyz, size, kind


def stage(tile, cache, images, out, begin=0.0, duration=10.0, stride=3, width=800):
    """Prepare calibrated front and oblique training views with a held-out split."""
    import cv2

    cv2.setNumThreads(2)
    tile, cache, images, out = map(Path, (tile, cache, images, out))
    if begin < 0 or not 0.5 <= duration <= 30 or stride < 1 or not 320 <= width <= 1920:
        raise ValueError("Invalid camera window or resolution")
    if out.exists() and any(out.iterdir()):
        raise ValueError("Choose a fresh training directory")
    net = RingNetwork.load(tile)
    report = json.loads((tile / "ring.json").read_text())
    with np.load(cache, allow_pickle=False) as source:
        meta = json.loads(source["metadata"].item())
        key = meta["sha256"]
        if not re.fullmatch("[0-9a-f]{64}", key):
            raise ValueError("Invalid cache identifier")
        records = [a for a in report["recordings"] if a["sha256"] == key]
        if not records or not np.allclose(source["axis"], net.xy, rtol=0, atol=1.0e-6):
            raise ValueError("Rebuild the ring using this cache first")
        t = (source["camera_ns"] - meta["epoch_ns"]) * 1.0e-9
        times = (t >= begin) & (t < begin + duration)
        names = source["names"]
        mask = np.zeros(len(names), bool)
        for c in ("nn", "ne", "nw"):
            mask[np.flatnonzero(times & np.char.startswith(names, c + "/"))[::stride]] = True
        ids = np.argsort(t[mask])
        time = t[mask][ids]
        names = names[mask][ids]
        poses = source["camera_to_tile"][mask][ids]
        poses[:, 2, 3] += records[0]["geometry"]["z_adjustment_m"]
        with np.load(tile / "ring.npz", allow_pickle=False) as road:
            if "source_z_corrections" in road:
                row = report["recordings"].index(records[0])
                distance, index = net.tree.query(poses[:, :2, 3])
                poses[:, 2, 3] += np.where(
                    distance < 12.0, road["source_z_corrections"][row, index], 0.0
                )
        lenses = source["intrinsics"][mask][ids]
    if len(time) < 12 or np.linalg.norm(np.ptp(poses[:, :2, 3], axis=0)) < 4:
        raise ValueError("Select a moving interval with sufficient calibrated views")
    if not all(re.fullmatch("n[new]/[0-9]+[.]jpg", str(n)) for n in names):
        raise ValueError("Unexpected camera filenames")
    front = np.char.startswith(names, "nn/")
    hold = np.zeros(len(names), bool)
    hold[np.flatnonzero(front)[3::11]] = True
    if not hold.any():
        raise ValueError("Insufficient front observations for holdout")
    out.mkdir(parents=True, exist_ok=True)
    xyz, size, kind = _seeds(net, poses, np.random.default_rng(19))
    best = np.full(len(xyz), np.inf, dtype=np.float32)
    colors = np.zeros(xyz.shape, dtype=np.uint8)
    files = []
    for i, name in enumerate(names):
        data = cv2.imread(str(images / key / name))
        if data is None:
            raise ValueError(f"Missing rectified JPEG {name}")
        rel = Path("images") / name
        (out / rel).parent.mkdir(parents=True, exist_ok=True)
        files.append(str(rel))
        h, w = data.shape[:2]
        height = round(h * width / w)
        img = cv2.resize(data, (width, height), interpolation=cv2.INTER_AREA)
        lenses[i] *= np.array([[width / w], [height / h], [1.0]])
        if not cv2.imwrite(str(out / rel), img, [cv2.IMWRITE_JPEG_QUALITY, 94]):
            raise OSError("Camera write failed")
        if hold[i]:
            continue
        pose = poses[i].astype("f4")
        optical = (xyz - pose[:3, 3]) @ pose[:3, :3]
        region = (
            (optical[:, 2] > 2.0)
            & (abs(optical[:, 0]) < optical[:, 2] * 0.75)
            & (abs(optical[:, 1]) < optical[:, 2] * 0.6)
        )
        ids = np.flatnonzero(region)
        pix = optical[region] @ lenses[i].astype("f4").T
        u, v = np.rint(pix[:, :2] / pix[:, 2:]).astype(np.int32).T
        valid = (
            (u >= 3) & (u < width - 3) & (v >= 3) & (v < (height * (0.90 if front[i] else 0.84)))
        )
        p, px, py = ids[valid], u[valid], v[valid]
        z = pix[valid, 2]
        # Z-buffer near-field kernels. A point behind a measured surface
        # cannot take its colour in that camera.
        depth = np.full(width * height, np.inf, dtype="f4")
        index = px + py * width
        np.minimum.at(depth, index, z)
        score = z * (1 + ((px - width * 0.5) / width) ** 2)
        choose = (z <= depth[index] + 0.25) & (score < best[p])
        colors[p[choose]] = img[py[choose], px[choose], ::-1]
        best[p[choose]] = score[choose]
    visible = np.isfinite(best)
    if visible.sum() < 100:
        raise ValueError("Insufficient seed visibility")
    np.savez(
        out / "scene.npz",
        names=files,
        times=time,
        poses=poses,
        K=lenses,
        holdout=hold,
        xyz=xyz[visible],
        scale=size[visible],
        rgb=colors[visible],
        kind=kind[visible],
    )
    record = {
        "source_sha256": key,
        "start_s": begin,
        "duration_s": duration,
        "views": len(names),
        "training_views": int((~hold).sum()),
        "held_out_front": int(hold.sum()),
        "road": int(((kind == 0) & visible).sum()),
        "static": int(((kind == 1) & visible).sum()),
        "background": int(((kind == 3) & visible).sum()),
        "seed_count": int(visible.sum()),
    }
    (out / "stage.json").write_text(json.dumps(record, indent=2) + "\n")
    return record


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for k in ("tile", "cache", "images", "out"):
        p.add_argument(k, type=Path)
    p.add_argument("--begin", type=float, default=0.0)
    p.add_argument("--duration", type=float, default=10.0)
    p.add_argument("--stride", type=int, default=3)
    p.add_argument("--width", type=int, default=800)
    print(json.dumps(stage(**vars(p.parse_args())), indent=2))


if __name__ == "__main__":
    main()
