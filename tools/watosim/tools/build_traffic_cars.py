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
"""Build the Ring Road sedan from Project Chrono's vehicle/sedan directory.

Usage: python tools/build_traffic_cars.py /path/to/vehicle/sedan
All distances are metres. Source OBJ files use +X forward, +Y left and +Z up.
Source material IDs follow the Blender names in sedan_chassis_vis.mtl.
"""

import argparse
from pathlib import Path

import numpy as np

PAINT, GLASS, TRIM, CHROME, HEAD, TAIL, TIRE, RIM, PLATE, TEXTURE, FLOOR, AMBER = range(12)
PALETTE = np.array(
    [
        [55, 107, 149],
        [34, 46, 56],
        [25, 29, 33],
        [191, 201, 209],
        [247, 241, 218],
        [181, 24, 29],
        [32, 33, 36],
        [164, 173, 182],
        [239, 239, 231],
        [255, 255, 255],
        [18, 19, 23],
        [245, 140, 28],
    ],
    dtype=np.uint8,
)


def unit(a):
    return a / np.maximum(np.linalg.norm(a, axis=-1, keepdims=True), 1e-15)


def read_obj(path):
    """Keep each position/normal pair, including split normals at hard seams."""
    pos, normals, corners, mats = [], [], [], []
    with path.open() as stream:
        for line in stream:
            words = line.split()
            if not words:
                continue
            if words[0] == "v":
                pos.append(list(map(float, words[1:])))
            if words[0] == "vn":
                normals.append(list(map(float, words[1:])))
            if words[0] == "usemtl":
                mat = 0 if words[1] == "None" else int(words[1].split(".")[-1])
            if words[0] == "f":
                if len(words) != 4:
                    raise ValueError(f"Expected triangle in {path}")
                corners.extend([int(i) - 1 for i in w.split("//")] for w in words[1:])
                mats.append(mat)
    pairs, index = np.unique(corners, axis=0, return_inverse=True)
    v = np.asarray(pos)[pairs[:, 0]]
    n = unit(np.asarray(normals)[pairs[:, 1]])
    f = index.reshape(-1, 3)
    a, b, c = v[f].transpose(1, 0, 2)
    vectors = np.cross(b - a, c - a)
    keep = np.linalg.norm(vectors, axis=1) > 1e-10
    f = f[keep]
    geometric = unit(vectors[keep])
    # Isolated slivers in the decimated body have tangential corner normals.
    bad = (n[f] * geometric[:, None, :]).sum(-1) <= 0
    ids = np.where(bad)[0]
    v = np.concatenate([v, v[f[bad]]])
    f[bad] = np.arange(len(n), len(v))
    n = np.concatenate([n, geometric[ids]])
    used, remap = np.unique(f, return_inverse=True)
    return v[used], remap.reshape(-1, 3), n[used], np.asarray(mats)[keep]


def body(source):
    v, f, n, slot = read_obj(source / "sedan_chassis_vis.obj")
    if set(slot) != set(range(1, 13)):
        raise ValueError("Unexpected Chrono chassis material slots")
    # 2 = steering wheel, 3 and 9–12 = seats, 5 = seals and grille, 6 = mirrors.
    ids = np.array(
        [FLOOR, PAINT, TRIM, TRIM, GLASS, TRIM, CHROME, HEAD, TAIL, TRIM, TRIM, TRIM, TRIM]
    )
    mat = ids[slot]
    x, y, z = v[f].mean(1).T
    if not ((x[slot == 7] > 1.8).all() and (x[slot == 8] < -2).all()):
        raise ValueError("The lamp positions disagree with +X forward")
    # Classify the authored recessed liners separately from the painted fenders.
    arch = (
        ((np.abs(x) - 1.388) ** 2 + (z - 0.164) ** 2 < 0.45**2) & (np.abs(y) < 0.825) & (z < 0.602)
    )
    under = (z < 0.025) & (n[f].mean(1)[:, 2] < -0.72)
    mat[(slot == 1) & (arch | under)] = FLOOR
    # Flat-shaded triangles on the glass break a continuous reflected skyline.
    # Match each pane's curvature with an analytic field and preserve its hard
    # rim where the glass turns into the frame.
    glass = np.unique(f[slot == 4])
    gx, gy, gz = v[glass].T
    # Cut along the A-pillar and exclude the narrower rear windscreen.
    side = (np.abs(gy) > 0.50) & (gx + 1.55 * gz < 2.295)
    lateral = np.column_stack((0.055 * (gx + 0.45), np.sign(gy), 0.26 + 0.37 * (gz - 1.07)))
    pane = np.column_stack((np.where(gx > 0, 0.443, -0.435), 0.24 * gy, np.ones_like(gz)))
    field = unit(np.where(side[:, None], lateral, pane))
    n[glass] = field
    # Several glass sections have inset, double-sided border strips. Reindex
    # their face normals independently of the outward pane.
    gf = f[slot == 4]
    a, b, c = v[gf].transpose(1, 0, 2)
    direction = unit(np.cross(b - a, c - a))
    bad = (n[gf] * direction[:, None]).sum(-1) <= 0.12
    rows = np.where(bad)[0]
    v = np.vstack((v, v[gf[bad]]))
    gf[bad] = np.arange(len(n), len(v))
    f[slot == 4] = gf
    n = np.vstack((n, direction[rows]))
    mat[(slot == 7) & (np.abs(y) > 0.74)] = AMBER
    mat[(slot == 8) & (np.abs(y) > 0.711) & (z < 0.708)] = AMBER
    used, remap = np.unique(f, return_inverse=True)
    return v[used], remap.reshape(-1, 3), n[used], mat


class Assembly:
    def __init__(self):
        self.parts = []
        self.size = 0

    def add(self, v, f, n, material, wheel=0, uv=None):
        ids = np.broadcast_to(material, (len(f),))
        if uv is None:
            uv = np.zeros((len(v), 2))
        self.parts.append((v, f + self.size, n, uv, ids, np.full(len(v), wheel)))
        self.size += len(v)

    def panel(self, sign, material, depth, y, z, width, height, taper=0.0, steps=12):
        """Curved, forward/back-facing sheet. UV increases rightward and upward."""
        u = np.linspace(0, 1, steps + 1)
        uv = np.stack(np.meshgrid(u, [0, 1]), axis=-1).reshape(-1, 2)
        a, b = (uv - 0.5).T
        lateral = y + sign * a * (width + taper * b)
        vertical = z + height * b
        vertices = np.column_stack([sign * depth(lateral, vertical), lateral, vertical])
        i = np.arange(steps)
        j = i + steps + 1
        f = np.vstack((np.stack([i, i + 1, j], 1), np.stack([j, i + 1, j + 1], 1)))
        n = np.zeros_like(vertices)
        p, q, r = vertices[f].transpose(1, 0, 2)
        for col in f.T:
            np.add.at(n, col, np.cross(q - p, r - p))
        self.add(vertices, f, unit(n), material, uv=uv)

    def hubcap(self, hub, side, wheel, dx, dz, radius, offset, mat, steps=16):
        angle = np.linspace(0, 2 * np.pi, steps, endpoint=False)
        ring = hub + np.column_stack(
            [
                dx + radius * np.cos(angle),
                np.full(steps, side * offset),
                dz - radius * side * np.sin(angle),
            ]
        )
        v = np.vstack((hub + [dx, side * offset, dz], ring))
        n = np.tile([0.0, side, 0.0], (steps + 1, 1))
        a = np.arange(1, steps + 1)
        self.add(v, np.stack([a * 0, a, np.roll(a, -1)], 1), n, mat, wheel)

    def combined(self):
        names = ("vertices", "triangles", "normals", "uv", "material", "wheel")
        return {
            k: np.concatenate(xs).astype(
                np.int32 if k in ("triangles", "material", "wheel") else np.float32
            )
            for k, xs in zip(names, zip(*self.parts, strict=True), strict=True)
        }


def trim(mesh):
    """Fit the intake, reflectors and plate recesses to the source bumper profiles."""

    def nose(y, z):
        return 2.362 + 0.165 * z - 0.458 * y**2 - 0.48 * y**6

    def tail(y, z):
        return 2.361 - 0.264 * y**2 + 1.55 * (z - 0.68) ** 2

    def grille(y, z):
        return 2.387 - 0.24 * y**2 - 0.116 * (z - 0.4)

    def forward(y, z):
        return nose(y, z) + 0.006

    mesh.panel(1, TRIM, nose, 0, 0.145, 0.825, 0.149, -0.09)
    for z in (0.102, 0.141, 0.18):
        mesh.panel(1, FLOOR, forward, 0, z, 0.79, 0.012)
    for z in (0.439, 0.486):
        mesh.panel(1, CHROME, grille, 0, z, 0.694, 0.009)
    for side in (-1, 1):
        mesh.panel(1, TRIM, forward, side * 0.564, 0.168, 0.186, 0.102, 0.016)
        mesh.panel(1, HEAD, lambda y, z: nose(y, z) + 0.009, side * 0.564, 0.182, 0.139, 0.018)
        mesh.panel(
            -1,
            TAIL,
            lambda y, z: 2.497 - 0.232 * y**2 - 0.59 * y**6,
            side * 0.592,
            0.253,
            0.157,
            0.032,
        )
    mesh.panel(-1, CHROME, lambda y, z: tail(y, z) + 0.01, 0, 0.789, 0.670, 0.014)
    for sign, z, fn in ((1, 0.304, nose), (-1, 0.678, tail)):
        mesh.panel(sign, TRIM, lambda y, z, fn=fn: fn(y, z) + 0.012, 0, z, 0.334, 0.168)
        mesh.panel(sign, PLATE, lambda y, z, fn=fn: fn(y, z) + 0.016, 0, z, 0.305, 0.152)


def build(source):
    mesh = Assembly()
    mesh.add(*body(source))
    trim(mesh)
    # Match the visual suspension to the two arch heights with ~5 cm clearance.
    # A small nose-down rake keeps the cabin rigid and both axles on level ground.
    tire = read_obj(source / "sedan_tire.obj")
    rim = read_obj(source / "sedan_rim.obj")
    radius = -tire[0][:, 2].min()
    angle = 0.018
    c, s = np.cos(angle), np.sin(angle)
    rot = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])
    for vertices, _, normals, *_ in mesh.parts:
        vertices[:] = vertices @ rot + [0, 0, radius - 0.181]
        normals[:] = normals @ rot
    # Keep the 2.776 m axle separation. Fit 205 mm treads inside the 1.74 m arches.
    hubs = np.array([[x, y, radius] for x in (1.388, -1.388) for y in (0.764, -0.764)])
    for wheel, hub in enumerate(hubs, start=1):
        side = np.sign(hub[1])
        mirror = np.array([1, side, 1])
        for (v, f, n, _), kind in ((tire, TIRE), (rim, RIM)):
            v = v.copy()
            if kind == RIM:
                v -= 0.5 * (v.min(axis=0) + v.max(axis=0))
            mat = np.full(len(f), kind)
            if kind == RIM:
                centres = v[f].mean(1)
                mat[centres[:, 1] < 0.06] = TRIM
                mat[(centres[:, 1] > 0.09) & (np.hypot(centres[:, 0], centres[:, 2]) > 0.176)] = (
                    CHROME
                )
            mesh.add(v * mirror + hub, f if side > 0 else f[:, ::-1], n * mirror, mat, wheel)
        mesh.hubcap(hub, side, wheel, 0, 0, 0.033, 0.104, CHROME)
        mesh.hubcap(hub, side, wheel, 0, 0, 0.025, 0.105, TRIM)
        for t in np.arange(5) * 2 * np.pi / 5:
            x, z = 0.046 * np.cos(t), 0.046 * np.sin(t)
            mesh.hubcap(hub, side, wheel, x, z, 0.011, 0.104, TRIM, 8)
            mesh.hubcap(hub, side, wheel, x, z, 0.007, 0.105, CHROME, 6)
    result = mesh.combined()
    vertices = result["vertices"]
    centre = 0.5 * (vertices.max(axis=0) + vertices.min(axis=0))
    centre[2] = vertices[:, 2].min()
    vertices -= centre
    result["hubs"] = (hubs - centre).astype(np.float32)
    result["rgb"] = PALETTE[result["material"]]
    validate(result)
    return result


def validate(data):
    v, f, n, w = (data[k] for k in ("vertices", "triangles", "normals", "wheel"))
    if not np.allclose(np.linalg.norm(n, axis=1), 1, atol=1e-5):
        raise ValueError("Invalid vertex normal")
    a, b, c = v[f].transpose(1, 0, 2)
    dot = (np.cross(b - a, c - a) * n[f].mean(axis=1)).sum(axis=1)
    if np.any(dot <= 0) or np.any(np.ptp(w[f], axis=1)):
        raise ValueError(f"Invalid winding or wheel assignment {np.sum(dot <= 0)}")
    for i, hub in enumerate(data["hubs"], start=1):
        pts = v[w == i]
        if abs(pts[:, 2].min()) > 1e-6 or abs(hub[2] - 0.339) > 0.002:
            raise ValueError("Incorrect tire ground contact")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("--out", type=Path, default=Path("watosim/assets/sedan.npz"))
    args = parser.parse_args()
    car = build(args.source)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.out, **car)
    print("Dimensions (m)", np.ptp(car["vertices"], axis=0))
    print("Hubs (m)", car["hubs"])
    print("Triangles per material", np.bincount(car["material"], minlength=12))
