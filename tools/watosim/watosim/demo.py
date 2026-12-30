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
"""Build a fictional, self-contained campus crossing for the local drive UI."""

import argparse
import shutil
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image

from .splats import _FIELDS, SH_DC
from .terrain import Terrain
from .tile_map import _latlon_coefficients

# Metres in the local frame. Y=0 is the centre of the ego lane.
DIVIDER = 1.85
EDGE = 4.25
TREES = [
    (x, DIVIDER + sign * 9.55)
    for sign in (-1, 1)
    for x in range(4 + sign * 3, 192, 15)
    if abs(x - 71) > 6
]


def _road(tile, rng):
    # The UTM anchor only exercises the GPS conversion. No surveyed route is implied.
    anchor = np.array([540000.0, 4815000.0, 325.0])
    x = np.arange(0, 158.25, 0.25)
    route = np.column_stack((x, np.zeros_like(x)))
    np.savez_compressed(
        tile / "map.npz",
        version=1,
        epsg=32617,
        origin=anchor,
        yaw=0.0,
        geodetic=_latlon_coefficients(anchor),
        route=route,
        stripe=route + [0, DIVIDER],
        width=2 * DIVIDER,
        segments=np.array([], dtype=int),
    )
    np.savez_compressed(
        tile / "path.npz", times=x / 8, points=np.column_stack((route, np.zeros_like(x)))
    )
    z = np.zeros((441, 161), dtype=np.float32)
    Terrain(np.array([-20, -40]), 0.5, z, np.full_like(z, 8, dtype=np.uint8)).save(
        tile / "terrain.npz"
    )

    # Sample asphalt, concrete, grass and the same crossing used by the junction preset.
    resolution = 0.05
    y, x = np.ogrid[-16:16:resolution, -10:190:resolution]
    d = abs(y - DIVIDER)
    crossing = (x >= 68) & (x <= 75)
    rgb = np.empty((y.size, x.size, 3), dtype=np.float32)
    rgb[:] = [99, 134, 77]
    rgb[((6.45 <= d) & (d < 8.6)) | (crossing & (d < 8.6))] = [180, 177, 165]
    rgb[(d < EDGE + 0.2) & ~crossing] = [202, 202, 197]
    rgb[d[:, 0] < EDGE] = [83, 86, 90]
    rgb[(d < 0.083) & ~crossing] = [246, 192, 49]
    rgb[(abs(d - 3.65) < 0.075) & ~crossing] = [233, 233, 222]
    rgb[(d < EDGE) & crossing & (d % 0.85 < 0.48)] = [225, 226, 217]
    for tx, ty in TREES:
        shade = ((x - tx - 1.5) ** 2 + (y - ty - 3.8) ** 2) / 13
        rgb *= (1 - 0.35 * np.clip((1 - shade) * 3, 0, 1))[..., None]
    rgb += rng.normal(0, 6, (*rgb.shape[:2], 1))
    Image.fromarray(rgb.clip(0, 255).astype(np.uint8)).save(tile / "surface.jpg", quality=91)
    np.savez_compressed(
        tile / "surface.npz",
        origin=[x.min(), y.min()],
        resolution=resolution,
        confidence=np.full(rgb.shape[:2], 255, np.uint8),
    )


def _scenery(tile, rng):
    # Colour and LiDAR use the same landmarks. Only trunks and facades are solid.
    splats = []
    solids = []

    def add(x, y, z, scale, color, *, solid=False):
        xyz = np.column_stack([a.ravel() for a in np.broadcast_arrays(x, y, z)])
        data = np.zeros((len(xyz), len(_FIELDS)), dtype="<f4")
        data[:, :3] = xyz
        data[:, 3:6] = (np.asarray(color) / 255 - 0.5) / SH_DC
        data[:, 6] = 5
        data[:, 7:10] = np.log(scale)
        data[:, 10] = 1
        splats.append(data)
        if solid:
            solids.append(xyz)

    # The chase camera overlays the high-resolution atlas on this ground plane.
    x, y = np.mgrid[-20:216:0.6, -30:30:0.6]
    d = np.abs(y.ravel() - DIVIDER)
    colors = np.where((d < EDGE)[:, None], [83, 86, 90], [99, 134, 77])
    colors[(d >= 6.45) & (d < 8.6)] = [180, 177, 165]
    add(x, y, 0, (0.55, 0.55, 0.025), colors)
    add(np.arange(-20, 216, 0.3), DIVIDER, 0.03, (0.33, 0.075, 0.01), [234, 184, 48])
    for tx, ty in TREES:
        wood = [74, 55, 42]
        add(tx, ty, np.arange(0.125, 5, 0.125), (0.10, 0.10, 0.12), wood, solid=True)
        tint = rng.uniform([53, 103, 36], [103, 146, 54])
        for k in range(10):
            angle = k * 2.4
            branch = np.array([np.cos(angle), np.sin(angle), 1.7]) * rng.uniform(0.8, 1.5)
            base = [tx, ty, 3.2 + 0.24 * k]
            add(*(base + np.linspace(0, 1, 24)[:, None] * branch).T, (0.06, 0.06, 0.06), wood)
            leaves = rng.normal(size=(130, 3))
            leaves = leaves[np.linalg.norm(leaves, axis=1) < 1.9]
            light = np.clip(
                0.90 + leaves @ [-0.13, -0.28, 0.27] + rng.normal(0, 0.22, len(leaves)), 0.3, 1.7
            )
            add(
                *(base + branch + leaves * [0.64, 0.62, 0.66]).T,
                (0.14, 0.14, 0.13),
                light[:, None] * tint,
            )

    # Distant silhouette beyond the end of the drivable road.
    for start in range(-38, 35, 12):
        y, z = np.mgrid[start : start + 11 : 0.5, 0 : rng.integers(8, 29) : 0.5]
        rgb = np.where((z.ravel() % 3 < 2)[:, None], [107, 135, 159], [201, 205, 213])
        add(rng.integers(197, 224), y, z, (0.08, 0.41, 0.41), rgb)

    for side in (-1, 1):
        for start in range(0, 201, 34):
            height = int(rng.integers(2, 5)) * 3
            facade = DIVIDER + side * rng.integers(12, 15)
            x, z = np.mgrid[start : start + 26 : 0.25, 0.125:height:0.25]
            tint = [176, 104, 69] if start % 3 else [199, 197, 183]
            windows = ((x.ravel() % 3) < 2.25) & ((z.ravel() % 3) > 1)
            rgb = np.where(windows[:, None], [48, 78, 98], tint)
            rgb[z.ravel() % 3 < 0.25] = [221, 215, 199]
            add(x, facade, z, (0.21, 0.035, 0.21), rgb, solid=True)
            for end in (start, start + 26):
                add(
                    end,
                    facade + side * (x - start) * 0.5,
                    z,
                    (0.035, 0.16, 0.21),
                    rgb * 0.71,
                    solid=True,
                )

    with (tile / "scene.ply").open("wb") as out:
        rows = np.vstack(splats)
        out.write(f"ply\nformat binary_little_endian 1.0\nelement vertex {len(rows)}\n".encode())
        for field in _FIELDS:
            out.write(f"property float {field}\n".encode())
        out.write(b"end_header\n")
        rows.astype("<f4", copy=False).tofile(out)

    cells = np.unique(np.floor(np.vstack(solids) / 0.25).astype(np.int32), axis=0)
    curbs = [
        [[a, y, 0, 0.14], [a + 1, y, 0, 0.14]]
        for y in (DIVIDER - EDGE, DIVIDER + EDGE)
        for a in range(180)
        if a < 68 or a >= 75
    ]
    np.savez_compressed(
        tile / "obstacles.npz",
        version=1,
        edge=0.25,
        cells=cells,
        support=np.ones(len(cells), np.int32),
        curbs=np.array(curbs, np.float32),
    )


def _chase(tile):
    """Use the WATO Kia Soul rendered at the fixed chase transform in web/view.js."""
    chase = tile / "chase"
    chase.mkdir()
    assets = Path(__file__).with_name("assets")
    for name in ("eve.png", "shadow.png"):
        shutil.copyfile(assets / name, chase / name)


def build(tile):
    """Generate in a scratch directory to avoid exposing incomplete tiles."""
    tile = Path(tile)
    if tile.exists():
        raise FileExistsError(f"Choose a new directory for the demo tile: {tile}")
    tile.parent.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(47)
    with TemporaryDirectory(dir=tile.parent) as tmp:
        root = Path(tmp)
        _road(root, rng)
        _scenery(root, rng)
        _chase(root)
        (root / "procedural.txt").write_text("Flat test crossing\n")
        root.rename(tile)
    return tile


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tile", type=Path, help="New directory for the generated tile")
    try:
        print(build(parser.parse_args().tile))
    except FileExistsError as exc:
        parser.error(str(exc))
