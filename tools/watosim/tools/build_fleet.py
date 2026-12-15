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
"""Convert Project Chrono 10 vehicle data into WATOSim's textured fleet and LODs.

Run from project root with path to data/vehicle. Reuses the SUV importer's
OBJ parser. Far meshes share a vertex per local grid cell and wheel group.
"""

import argparse
from pathlib import Path

import numpy as np
from build_traffic_suv import read_obj
from PIL import Image

from watosim.fleet import FLEET

SOURCES = {
    "bus": (
        "citybus",
        "CityBus_Vis",
        "CityBusTire",
        "CityBusRim",
        15,
        [(0.0, 1.1275), (-7.184, 1.103)],
    ),
    "truck": (
        "truck",
        "truck_chassis_red",
        "truck_tire",
        "truck_rim",
        11,
        [(0.0, 1.185), (-5.946, 1.185), (-7.848, 1.185)],
    ),
    "van": (
        "VW_microbus",
        "van_chassis_cream",
        "van_tire",
        "van_rim",
        13,
        [(-0.04, 0.7275), (-2.4, 0.7275)],
    ),
}


def unit(v):
    return v / np.maximum(1e-10, np.linalg.norm(v, axis=-1, keepdims=True))


def save(path, v, n, uv, f, m, c, w, h):
    assert np.isfinite(v).all() and np.isfinite(n).all() and np.isfinite(uv).all()
    assert np.all(np.ptp(w[f], axis=1) == 0)
    np.savez_compressed(
        path,
        vertices=v.astype("f"),
        normals=n.astype("f"),
        uv=uv.astype("f"),
        triangles=f.astype("i"),
        material=m.astype("i"),
        rgb=c.astype("u1"),
        wheel=w.astype("i"),
        hubs=h.astype("f"),
    )
    print(path.name, len(f), "triangles", np.round(np.ptp(v, axis=0), 4), "lamps", sum(m == 5))


def lod(path):
    """Keep axes, wheel anchors and the full size metadata from LOD0."""
    d = np.load(path)
    v, n, w, f = [d[k] for k in ("vertices", "normals", "wheel", "triangles")]
    cell = {"sedan": 0.067, "suv": 0.073, "bus": 0.094, "truck": 0.089, "van": 0.063}[path.stem]
    keys = np.column_stack((np.rint(v / cell), w))
    refs, index = np.unique(keys, axis=0, return_inverse=True)
    index = index.ravel()

    def average(field):
        return np.stack([np.bincount(index, weights=x) / np.bincount(index) for x in field.T], 1)

    verts = average(v)
    norms = unit(average(n))
    tri = index[f]
    clean = np.where((np.diff(np.sort(tri, axis=1), axis=1) > 0).all(1))[0]
    _, unique = np.unique(np.sort(tri[clean], axis=1), axis=0, return_index=True)
    keep = clean[unique]
    save(
        path.with_stem(path.stem + "-far"),
        verts,
        norms,
        np.zeros((len(verts), 2)),
        tri[keep],
        d["material"][keep],
        d["rgb"][keep],
        refs[:, -1],
        d["hubs"],
    )


def atlas(path, files, main, dest):
    sources = {}
    for file in files:
        for line in (path / (file + ".mtl")).read_text().splitlines():
            if line.startswith("newmtl "):
                shader = int(line.split()[1].split("SG")[0].removeprefix("lambert"))
            elif line.startswith("map_Kd "):
                if shader not in sources:
                    sources[shader] = path / line.split()[1]
    # Chassis fills the left two-thirds. Wheel and interior share right edge.
    img = Image.new("RGB", (2048, 1536), (32, 32, 36))
    slots = {}
    for i, key in enumerate([main] + sorted(set(sources) - {main})):
        x, y, s = (4, 4, 1528) if i == 0 else (1540, 4 + 512 * (i - 1), 504)
        with Image.open(sources[key]) as raw:
            img.paste(raw.convert("RGB").resize((s, s), Image.Resampling.LANCZOS), (x, y))
        slots[key] = np.array([x, y, s])
    img.save(dest, quality=94, subsampling=0, optimize=True)
    return np.asarray(Image.open(dest)), slots


def destination():
    """A fictional amber matrix destination display inside the bus front bezel."""
    font = {
        "0": [14, 17, 17, 17, 17, 17, 14],
        "7": [31, 1, 2, 4, 8, 8, 8],
        " ": [0] * 7,
        "C": [15, 16, 16, 16, 16, 16, 15],
        "A": [14, 17, 17, 31, 17, 17, 17],
        "M": [17, 27, 21, 21, 17, 17, 17],
        "P": [30, 17, 17, 30, 16, 16, 16],
        "U": [17, 17, 17, 17, 17, 17, 14],
        "S": [15, 16, 16, 14, 1, 1, 30],
    }
    vertices = []
    for col, letter in enumerate("07 CAMPUS"):
        for row, bits in enumerate(font[letter]):
            for index in range(5):
                if bits & (16 >> index):
                    y = (col * 6 + index - 26) * 0.029
                    z = 2.624 + (0.03 * (3 - row))
                    for dy, dz in (
                        (-0.012, -0.012),
                        (0.012, -0.012),
                        (0.012, 0.012),
                        (-0.012, 0.012),
                    ):
                        vertices.append([6.009 - 0.055 * (z - 2.624), y + dy, z + dz])
    return np.array(vertices)


def build(name, root, output):
    folder, body, tire, rim, paint, axles = SOURCES[name]
    d = root / folder
    tex, slots = atlas(d, [body, tire, rim], paint, output / (name + "-atlas.jpg"))
    opacity = np.asarray(Image.open(next((d / "textures").glob("*Opacity.jpg"))).convert("L"))

    def component(source, part):
        path = d / (source + ".obj")
        if name == "van" and part:
            # This pair of low-poly wheel OBJs has neither UVs nor normals.
            lines = path.read_text().splitlines()
            v = np.array([r.split()[1:4] for r in lines if r.startswith("v ")], float)
            polygons = [[int(q) - 1 for q in r.split()[1:]] for r in lines if r.startswith("f ")]
            f = np.array([(p[0], p[i - 1], p[i]) for p in polygons for i in range(2, len(p))])
            a, b, c = v[f].transpose(1, 0, 2)
            n = np.zeros_like(v)
            np.add.at(n, f, np.cross(b - a, c - a)[:, None, :])
            return (
                v,
                unit(n),
                np.zeros((len(v), 2)),
                f,
                np.full(len(f), part),
                np.full((len(f), 3), 38 if part == 6 else 148),
            )
        points, coords, normals, faces, mat = read_obj(path)
        keys = np.column_stack([faces.reshape(-1, 3), np.repeat(mat, 3)])
        refs, idx = np.unique(keys, axis=0, return_inverse=True)
        vi, ti, ni, slot = refs.T
        v, n = points[vi], unit(normals[ni])
        f = idx.reshape(-1, 3)
        raw = coords[ti].clip(0, 1)
        uv = np.empty_like(raw)
        for k, (x, y, size) in slots.items():
            mask = slot == k
            uv[mask] = ([x, 1536 - y - size] + raw[mask] * (size - 1) + 0.5) / [2048, 1536]
        x, y = np.rint(uv[f].mean(1) * [2047, 1535]).astype(int).T
        rgb = tex[1535 - y, x]
        m = np.full(len(f), part or 9)
        if not part:
            px, py = np.rint(raw[f].mean(1) * (np.array(opacity.shape[::-1]) - 1)).astype(int).T
            m[(mat == paint) & (opacity[~py, px] < 170)] = 1
            x, y, z = v[f].mean(1).T
            red = (rgb[:, 0] > 92) & (rgb[:, 0] > 1.5 * rgb[:, 1]) & (rgb[:, 0] > 1.6 * rgb[:, 2])
            m[(x < np.min(x) + 0.4) & (abs(y) > np.ptp(y) * 0.22) & red] = 5
            # Paint masks use the original authored material and local coordinates.
            # Keep the white cab fascia unlit. A centre-only brightness threshold
            # would turn some long body triangles into additional headlights.
            val = rgb.mean(axis=1)
            if name == "truck":
                m[red & (x > -0.55) & (m == 9)] = 0
                m[(val < 48) & (x > 0.91) & (z > 1.54) & (z < 2.47) & (m == 9)] = 1
            elif name == "van":
                m[
                    (mat == paint)
                    & (val > 166)
                    & (rgb[:, 0].astype(float) - rgb[:, 2] > 6)
                    & (m == 9)
                ] = 0
            elif name == "bus":
                m[(val > 175) & (z < 1.32) & (m == 9)] = 0
                m[
                    (x > 2.126)
                    & (abs(y) > 0.771)
                    & (abs(y) < 1.116)
                    & (z > 0.647)
                    & (z < 0.786)
                    & (val > 87)
                ] = 4
        return v, n, uv, f, m, rgb

    shell = component(body, 0)
    tyre = component(tire, 6)
    alloy = component(rim, 7)
    # Centre every tyre about its measured bounding box. Retain rim offset to sidewall.
    tc = (tyre[0].max(0) + tyre[0].min(0)) / 2
    radius = np.ptp(tyre[0], 0)[2] * 0.5
    hubs = np.array([[x, y * side, radius] for x, y in axles for side in (1, -1)])
    shell[0][:, 2] += 0 if name == "bus" else radius
    parts = [(*shell, np.zeros(len(shell[0]), int))]
    count = len(shell[0])
    for wheel, hub in enumerate(hubs, 1):
        side = np.array([1, 1, 1] if hub[1] > 0 else [-1, -1, 1])
        for v, n, uv, f, m, c in (tyre, alloy):
            parts.append(
                ((v - tc) * side + hub, n * side, uv, f + count, m, c, np.full(len(v), wheel))
            )
            count += len(v)
    v, n, uv, f, m, c, w = [np.concatenate(a) for a in zip(*parts, strict=True)]
    mid = (v.min(0) + v.max(0)) / 2
    mid[2] = v[:, 2].min()
    scale = FLEET[name]["size"] / np.ptp(v, 0)
    v = (v - mid) * scale
    n = unit(n / scale)
    if name == "bus":
        dots = destination()
        q = np.arange(len(dots)).reshape(-1, 4)
        f = np.vstack([f, q[:, [0, 1, 2]] + len(v), q[:, [0, 2, 3]] + len(v)])
        v = np.vstack([v, dots])
        n = np.vstack([n, np.tile([1.0, 0.0, 0.0], (len(dots), 1))])
        uv = np.vstack([uv, np.zeros((len(dots), 2))])
        m = np.r_[m, np.full(len(dots) // 2, 12)]
        c = np.vstack([c, np.tile([255, 173, 44], (len(dots) // 2, 1))])
        w = np.r_[w, np.zeros(len(dots), int)]
    save(
        output / (name + ".npz"),
        v,
        n,
        uv,
        f,
        m,
        c,
        w,
        (hubs - mid) * scale,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("--out", type=Path, default=Path("watosim/assets"))
    args = parser.parse_args()
    for key in SOURCES:
        build(key, args.source, args.out)
    for key, item in FLEET.items():
        if item["kind"] == "car":
            lod(args.out / (key + ".npz"))
