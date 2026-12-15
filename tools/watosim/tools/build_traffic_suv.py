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
"""Pack the Project Chrono Nissan Patrol OBJs into a single indexed traffic asset.

Run with the Nissan_Patrol directory from Chrono's vehicle data. The source
files stay untouched. Only NumPy and Pillow are needed for the conversion.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from PIL import Image

# Pixel rectangles in the packed JPEG, addressed from the top left.
ATLAS = 4096
PADDING = 8
SLOTS = {
    "Chassis": (0, 0, 2048),
    "Exterior": (2048, 0, 2048),
    "Wheel": (0, 2048, 2048),
    "Interior": (2048, 2048, 1024),
    "Lights": (3072, 2048, 1024),
    "Tail": (2048, 3072, 1024),
    "Signal": (3072, 3072, 1024),
}
# Atlas slot for each Blender lambertN shader in the original MTL.
LAYERS = np.array(["", "", "Lights", "Lights", "Tail", "Chassis", "Exterior", "Wheel", "Interior"])


def read_obj(path):
    vertices, uv, normals, faces, material = [], [], [], [], []
    layers = {"v": vertices, "vt": uv, "vn": normals}
    for line in path.read_text().splitlines():
        row = line.split()
        if not row:
            continue
        if row[0] in layers:
            layers[row[0]].append(list(map(float, row[1:])))
        elif row[0] == "usemtl":
            shader = int(row[1].removeprefix("lambert").split("SG")[0])
        elif row[0] == "f":
            corners = [[int(i) - 1 for i in item.split("/")] for item in row[1:]]
            for i in range(1, len(corners) - 1):
                faces.append([corners[0], corners[i], corners[i + 1]])
                material.append(shader)
    return tuple(np.asarray(a) for a in (vertices, uv, normals, faces, material))


def make_atlas(textures, destination):
    atlas = Image.new("RGB", (ATLAS, ATLAS))
    for key, (x, y, width) in SLOTS.items():
        source = "Lights" if key in ("Tail", "Signal") else key
        file = textures / f"Nissan_Chassis_OBJ_0331_Nissan_{source}_BaseColor.jpg"
        size = width - 2 * PADDING
        with Image.open(file) as raw:
            tile = raw.convert("RGB").resize((size, size), Image.Resampling.LANCZOS)
        if source != key:
            # The source lens map is greyscale and shared by every light. Keep
            # its highlights while adding the colour of each rear or signal lens.
            base = [148, 9, 12] if key == "Tail" else [181, 76, 5]
            gain = [0.62, 0.20, 0.12] if key == "Tail" else [0.49, 0.60, 0.15]
            intensity = np.asarray(tile.convert("L"), np.float32)[..., None]
            tile = Image.fromarray(np.clip(base + intensity * gain, 0, 255).astype(np.uint8))
        pixels = np.pad(
            np.asarray(tile), ((PADDING, PADDING), (PADDING, PADDING), (0, 0)), mode="edge"
        )
        atlas.paste(Image.fromarray(pixels), (x, y))
    atlas.save(destination, quality=96, subsampling=0, optimize=True)
    with Image.open(destination) as final:
        return np.asarray(final.convert("RGB"))


def pack_uv(uv, layer):
    """Keep V upward. Flip V only at image sampling time."""
    result = np.empty_like(uv)
    for name, (x, y, width) in SLOTS.items():
        keep = layer == name
        origin = [x + PADDING, ATLAS - y - width + PADDING]
        result[keep] = (np.clip(uv[keep], 0, 1) * (width - 2 * PADDING - 1) + origin) / (ATLAS - 1)
    return result


def sample(image, uv):
    x, y = np.rint(uv * [image.shape[1] - 1, image.shape[0] - 1]).astype(int).T
    return image[-1 - y, x]


def convert(source, name, atlas, opacity):
    points, coords, normals, faces, shader = read_obj(source / f"suv_{name}.obj")
    x, y, z = points[faces[:, :, 0]].mean(axis=1).T
    layer = LAYERS[shader].copy()
    layer[(shader == 3) & (x < 0)] = "Tail"
    layer[((shader == 3) & (x > 0)) | ((shader == 4) & (z > 0.565))] = "Signal"
    # Preserve the source normal and UV seams. Faces using different lamp
    # colours also need separate vertices in the single-atlas representation.
    slots = list(SLOTS)
    slot = np.array([slots.index(a) for a in layer])
    keys = np.column_stack([faces.reshape(-1, 3), np.repeat(slot, 3)])
    refs, inverse = np.unique(keys, axis=0, return_inverse=True)
    vi, ti, ni, li = refs.T
    vertices = points[vi]
    normal = normals[ni]
    normal /= np.linalg.norm(normal, axis=1, keepdims=True)
    uv = pack_uv(coords[ti], np.asarray(slots)[li])
    triangles = inverse.reshape(-1, 3)
    rgb = sample(atlas, uv[triangles].mean(axis=1))
    value = rgb.mean(axis=1)

    mat = np.full(len(shader), 9, dtype=np.int32)
    if name in ("rim", "tire"):
        mat[:] = 7 if name == "rim" else 6
    else:
        # Opaque trim and tinted glazing share the same body texture.
        glass = sample(opacity, np.clip(coords[faces[:, :, 1]].mean(axis=1), 0, 1)) < 180
        shell = (shader == 5) | (shader == 6)
        mat[shell] = 0
        mat[shell & (value < 117)] = 2
        mat[shell & (value >= 186)] = 3
        mat[(shader == 5) & glass] = 1
        mat[(shader == 6) & (value < 95) & (z < 0.02) & (abs(y) < 0.91)] = 10
        mat[(shader == 6) & (x < -4.0) & (y > 0.33) & (z < 0.71) & (value > 230)] = 8
        mat[(shader == 6) & (x > 0.88) & (abs(y) < 0.32) & (z < 0.44) & (value > 230)] = 8
        # The rear spare and rim are part of the stationary body mesh.
        mat[shader == 7] = 6
        mat[(shader == 7) & (value > 35)] = 7
        mat[layer == "Lights"] = 4
        mat[(shader == 2) & (abs(y) < 0.4) & (value < 30)] = 2
        mat[(shader == 5) & (x > 0.38) & (z > 0.42) & (value > 201)] = 4
        mat[layer == "Tail"] = 5
        mat[layer == "Signal"] = 11
    return vertices, normal, uv, triangles, mat, rgb


def build(source: Path, output: Path):
    output.mkdir(parents=True, exist_ok=True)
    atlas = make_atlas(source / "textures", output / "suv-atlas.jpg")
    with Image.open(source / "textures/Nissan_Chassis_Opacity.jpg") as im:
        alpha = np.asarray(im.convert("L"))
    body, tire, rim = [convert(source, k, atlas, alpha) for k in ("chassis", "tire", "rim")]
    # X = suspension location plus spindle offset from the original Chrono
    # JSON. Use level rest height with hubs at the centre of the wheel arches.
    hubs = np.array(
        [[0.00545, 0.960, 0.0], [0.00545, -0.960, 0.0], [-3.264, 1.010, 0.0], [-3.264, -1.010, 0.0]]
    )
    parts = [(*body, np.zeros(len(body[0]), int))]
    count = len(body[0])
    for identifier, centre in enumerate(hubs, 1):
        # Both OBJs are authored for the left side. Rotate right wheels by
        # 180 degrees around Z, retaining outward winding and sidewall normals.
        rotation = np.array([1, 1, 1] if centre[1] > 0 else [-1, -1, 1])
        for v, n, uv, f, m, c in (tire, rim):
            parts.append(
                (
                    v * rotation + centre,
                    n * rotation,
                    uv,
                    f + count,
                    m,
                    c,
                    np.full(len(v), identifier),
                )
            )
            count += len(v)
    v, n, uv, f, m, c, wheel = [np.concatenate(items) for items in zip(*parts, strict=True)]
    shift = (v.min(0) + v.max(0)) * 0.5
    shift[2] = v[:, 2].min()
    v -= shift
    hubs -= shift
    if not np.allclose(v[wheel > 0, 2].min(), 0) or not np.all(np.isfinite(n)):
        raise ValueError("Invalid wheel placement or normals")
    np.savez_compressed(
        output / "suv.npz",
        vertices=v.astype(np.float32),
        triangles=f.astype(np.int32),
        normals=n.astype(np.float32),
        uv=uv.astype(np.float32),
        material=m.astype(np.int32),
        rgb=c.astype(np.uint8),
        wheel=wheel.astype(np.int32),
        hubs=hubs.astype(np.float32),
    )
    print(len(v), "vertices,", len(f), "triangles. Size in metres", np.ptp(v, axis=0))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="Chrono data/vehicle/Nissan_Patrol directory")
    parser.add_argument(
        "--output", type=Path, default=Path(__file__).resolve().parents[1] / "watosim/assets"
    )
    build(**vars(parser.parse_args()))
