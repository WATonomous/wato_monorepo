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
"""Bake camera detail onto measured terrain in the local frame of a learned tile."""

import argparse
from pathlib import Path

import numpy as np

from .terrain import Terrain


def bake(tile, resolution=0.014):
    import cv2

    cv2.setNumThreads(3)
    z = Terrain.load(tile / "terrain.npz")
    scene = np.load(tile / "scene.npz")
    path = np.load(tile / "path.npz")["points"]
    origin = np.array([path[0, 0], path[:, 1].min() - 14.0])
    end = np.array([path[-1, 0] + 10.0, path[:, 1].max() + 14.0])
    nx, ny = np.ceil((end - origin) / resolution).astype(int)
    field = np.zeros((ny, nx, 4), np.float32)
    gx = origin[0] + np.arange(nx, dtype=np.float32) * np.float32(resolution)
    gy = origin[1] + np.arange(ny, dtype=np.float32) * np.float32(resolution)
    height = np.empty((ny, nx), np.float32)
    for j in range(0, nx, 250):
        block = slice(j, j + 250)
        height[:, block] = z.height(gx[block], gy[:, None])
    for pose, K, name, holdout in zip(
        scene["poses"], scene["K"], scene["names"], scene["holdout"], strict=True
    ):
        if holdout:
            continue
        forward = "images/nn/" in name
        # Limit each camera to a near patch, favouring the highest resolution observations.
        image = cv2.imread(str(tile / name))
        h, w = image.shape[:2]
        cx, cy, cz = pose[:3, 3]
        lo, hi = (2.8, 10.4) if forward else (0.4, 12.0)
        x0, x1 = gx.searchsorted([cx + lo, cx + hi])
        if forward:
            left, right = -6.0, 6.0
        elif "nw/" in name:
            left, right = 1.0, 14.0
        else:
            left, right = -14.0, -1.0
        y0, y1 = gy.searchsorted([cy + left, cy + right])
        sx, sy = slice(x0, x1), slice(y0, y1)
        if x1 <= x0 or y1 <= y0:
            continue
        x = (gx[sx] - cx).astype("f4")
        y = (gy[sy, None] - cy).astype("f4")
        dz = (height[sy, sx] - cz).astype("f4")
        a, b, c = (K @ pose[:3, :3].T).astype("f4")
        depth = c[0] * x + c[1] * y + c[2] * dz
        inv = 1.0 / np.maximum(depth, 0.01)
        u = (a[0] * x + a[1] * y + a[2] * dz) * inv
        v = (b[0] * x + b[1] * y + b[2] * dz) * inv
        edge = np.minimum(np.minimum(u, w - u), (0.92 if forward else 0.842) * h - v)
        weight = np.clip((edge - 7.0) / 68.0, 0.0, 1.0) ** 2
        weight *= np.clip(depth - 2.8, 0.0, 1.0) * np.exp(-0.89 * (depth - 5.0))
        weight *= np.clip((x - lo) * 1.5, 0.0, 1.0) * np.clip((hi - x) * 1.5, 0.0, 1.0)
        values = cv2.remap(image, u, v, cv2.INTER_LINEAR)
        patch = field[sy, sx]
        patch[:, :, :3] += weight[:, :, None] * values
        patch[:, :, 3] += weight
    alpha = field[:, :, 3]
    rgb = (field[:, :, :3] / np.maximum(alpha[:, :, None], 1e-8)).clip(0, 255).astype("u1")
    if not cv2.imwrite(str(tile / "surface.jpg"), rgb, [cv2.IMWRITE_JPEG_QUALITY, 97]):
        raise OSError("Failed to write surface")
    np.savez_compressed(
        tile / "surface.npz",
        origin=origin,
        resolution=resolution,
        confidence=(np.clip(alpha / 0.002, 0, 1) * 255).astype("u1"),
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("tile", type=Path)
    p.add_argument("--resolution", type=float, default=0.014)
    bake(**vars(p.parse_args()))
