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
"""Detailed road meshes for the viewer and for camera-image ray tracing."""

from __future__ import annotations

from functools import lru_cache
from pathlib import Path

import numpy as np

from .fleet import FLEET

ROOT = Path(__file__).with_name("assets")
NAMES = tuple(k for k, v in FLEET.items() if v["kind"] == "car")


def catalog():
    """Only registered motor vehicles may be requested over the wire."""
    return {name: FLEET[name] for name in NAMES}


@lru_cache(maxsize=10)
def load_car(name):
    if name.removesuffix("-far") not in NAMES:
        raise ValueError("Unknown car asset")
    with np.load(ROOT / (name + ".npz"), allow_pickle=False) as source:
        car = {key: source[key] for key in source.files}
    v = car["vertices"]
    car["size"] = np.ptp(v, axis=0)
    car["offset"] = (v.min(0) + v.max(0)) * 0.5
    car["offset"][2] = v[:, 2].min()
    if not np.isfinite(v).all() or (car["size"] <= 0).any():
        raise ValueError("Bad mesh dimensions")
    if name.endswith("-far"):
        # Preserve the full model origin instead of allowing a jump on LOD switch.
        source = load_car(name[:-4])
        car["size"] = source["size"]
        car["offset"] = source["offset"]
    return car


@lru_cache(maxsize=20)
def vertex_buffer(name, *, compact=False):
    """16 little-endian floats per corner. Rigid wheels use local offsets from the hub."""
    mesh = load_car(name)
    f = mesh["triangles"]
    verts = mesh["vertices"] - mesh["offset"]
    wheel = mesh["wheel"].astype(int)
    hubs = np.vstack((np.zeros((1, 3)), mesh["hubs"]))
    relative = np.where((wheel > 0)[:, None], mesh["vertices"] - hubs[wheel], 0)
    packed = np.zeros((len(f), 3, 16), "<f4")
    packed[:, :, :3] = verts[f]
    packed[:, :, 3:6] = mesh["normals"][f]
    packed[:, :, 6:8] = mesh["uv"][f]
    packed[:, :, 8:11] = mesh["rgb"][:, None, :] / 255.0
    packed[:, :, 11] = mesh["material"][:, None]
    packed[:, :, 12:15] = relative[f]
    packed[:, :, 15] = (wheel > 0)[f]
    header = np.array([*mesh["size"], len(f) * 3], "<f4")
    if compact:
        # The sign of the corner count identifies the indexed protocol.
        # Half-float attributes except UNORM16 UVs to preserve the 4K atlas.
        header[3] *= -1
        half = packed.astype("<f2")
        half.view("<u2")[:, :, 6:8] = np.rint(packed[:, :, 6:8].clip(0.0, 1.0) * 65535).astype(
            "<u2"
        )
        unique, indices = np.unique(half.view("V32").ravel(), return_inverse=True)
        return (
            header.tobytes()
            + np.array([len(unique)], "<u4").tobytes()
            + unique.tobytes()
            + indices.astype("<u4").tobytes()
        )
    return header.tobytes() + packed.tobytes()


def geometry(actor, *, far=False):
    model = load_car(actor["model"] + ("-far" if far else ""))
    local = model["vertices"] - model["offset"]
    normals = model["normals"].copy()
    wheel = model["wheel"].astype(int)
    rolling = wheel > 0
    pivot = model["hubs"][wheel[rolling] - 1] - model["offset"]
    phi = actor.get("phase", 0.0)
    c, s = np.cos(phi), np.sin(phi)
    spin = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]], np.float32)
    local[rolling] = (local[rolling] - pivot) @ spin + pivot
    normals[rolling] = normals[rolling] @ spin
    if steer := actor.get("steer", 0.0):
        front = (wheel == 1) | (wheel == 2)
        pivot = model["hubs"][wheel[front] - 1] - model["offset"]
        c, s = np.cos(steer), np.sin(steer)
        yaw = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]], np.float32)
        local[front] = (local[front] - pivot) @ yaw + pivot
        normals[front] = normals[front] @ yaw
    roll, pitch, heave = (actor.get(k, 0.0) for k in ("roll", "pitch", "heave"))
    if roll or pitch or heave:
        c, s = np.cos(roll), np.sin(roll)
        a, b = np.cos(pitch), np.sin(pitch)
        body = np.array([[1, 0, 0], [0, c, s], [0, -s, c]]) @ np.array(
            [[a, 0, b], [0, 1, 0], [-b, 0, a]]
        )
        local[~rolling] = local[~rolling] @ body + [0, 0, heave]
        normals[~rolling] = normals[~rolling] @ body
    scale = np.array([actor["length"], actor["width"], actor["height"]], np.float32) / model["size"]
    a = actor["yaw"]
    c, s = np.cos(a), np.sin(a)
    rot = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]], np.float32)
    center = np.array([actor["x"], actor["y"], actor["z"]], np.float32)
    return local * scale @ rot + center, (normals / scale) @ rot, model


def unit(v):
    return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-6)


def pose(actor, eye, environment=None):
    center = np.array([actor["x"], actor["y"], actor["z"]])
    far = np.linalg.norm(center - eye) > FLEET[actor["model"]]["lod"]
    xyz, normal, mesh = geometry(actor, far=far)
    faces = mesh["triangles"]
    mid = xyz[faces].mean(1)
    n = unit(normal[faces].mean(1))
    v = unit(np.asarray(eye, dtype=np.float32) - mid)
    nv = (n * v).sum(1, keepdims=True)
    n = np.where(nv < 0, -n, n)
    r = 2 * np.abs(nv) * n - v
    fresnel = (1 - np.abs(nv)) ** 4
    sun = np.array([-0.24, -0.56, 0.793], np.float32)
    key = np.maximum((n * sun).sum(1, keepdims=True), 0)
    spec = np.maximum((r * sun).sum(1, keepdims=True), 0) ** 70
    reflection = np.where(r[:, 2:3] > 0.2, [0.66, 0.78, 0.91], [0.19, 0.26, 0.23])
    if environment is not None:
        h, w = environment.shape[:2]
        u = ((np.arctan2(r[:, 1], r[:, 0]) / (2 * np.pi) + 0.5) * w).astype(int) % w
        t = np.clip(((0.52 - r[:, 2] * 0.74) * h).astype(int), 0, h - 1)
        reflection = reflection * 0.55 + environment[t, u] / 255.0 * 0.45
    m = mesh["material"]
    base = mesh["rgb"].astype(np.float32) / 255.0
    paint = np.array(list(bytes.fromhex(actor["color"].lstrip("#")))) / 255.0
    if actor["model"] == "suv":
        base[m == 0] *= paint / np.array([0.659, 0.671, 0.690])
    else:
        base[m == 0] = paint
    shade = (0.56 + 0.20 * n[:, 2:3] + 0.48 * key) * (
        0.65 + 0.35 * np.clip((mid[:, 2:3] - actor["z"]) / 0.52, 0, 1)
    )
    rgb = base * shade
    lacquer = rgb * (1 - 0.25 * fresnel) + reflection * (0.16 + 0.38 * fresnel) + spec * 0.65
    glass = (
        np.array([0.038, 0.061, 0.082])
        + reflection * (0.31 + 0.52 * fresnel + 0.24 * np.maximum(0, n[:, 2:3]))
        + spec * 0.45
    )
    metal = rgb * 0.38 + reflection * 0.68 + 0.18 + spec
    brake = bool(actor.get("brake", False))
    tail = (
        np.array([1.0, 0.06, 0.025] if brake else [0.36, 0.004, 0.007])
        + base * (0.18 if brake else 0.22)
        + spec * 0.18
    )
    for k, c in [
        (0, lacquer),
        (1, glass),
        (3, metal),
        (4, rgb * 0.72 + 0.28 + spec),
        (5, tail),
        (7, metal * 0.89),
        (8, base * 0.92),
        (12, base),
        (9, rgb * 0.95 + reflection * (0.05 + 0.16 * fresnel) + spec * 0.32),
        (11, np.array([0.91, 0.45, 0.04]) + rgb * 0.12),
    ]:
        rgb[m == k] = c[m == k]
    rgb[(m != 5) & (m != 12)] *= float(actor.get("illumination", 1.0))
    # Soft underbody patch at ground level, in the same depth buffer as the wheels.
    rings = 32
    t = np.arange(rings) * (2 * np.pi / rings)
    unit_xy = np.stack(
        (
            np.sign(np.cos(t)) * np.sqrt(np.abs(np.cos(t))),
            np.sign(np.sin(t)) * np.sqrt(np.abs(np.sin(t))),
        ),
        1,
    )
    a = actor["yaw"]
    rot = np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]])
    xy = unit_xy * [actor["length"] * 0.5, actor["width"] * 0.5] @ rot
    shadow = [np.array([[actor["x"] + 0.055, actor["y"] + 0.11, actor["z"] + 0.013]])]
    tri = []
    alphas = []
    # Grow the penumbra away from the sun. Less shift at contact than at the outer edge.
    for j, amount in enumerate((0.9, 0.97, 1.04, 1.11, 1.18)):
        offset = np.array([0.027, 0.063, 0.0]) * actor["height"] * j * 0.28
        shadow.append(np.column_stack((amount * xy, np.zeros(rings))) + shadow[0] + offset)
        start = len(xyz) + 1 + j * rings
        for i in range(rings):
            first = start + i
            u = start + (i + 1) % rings
            if j == 0:
                tri.append((len(xyz), first, u))
                alphas.append(177)
            else:
                tri.extend(((first - rings, first, u), (u, u - rings, first - rings)))
                alphas.extend([int(170 * (1 - j / 5) ** 1.4)] * 2)
    colors = np.column_stack((np.clip(rgb * 255 + 0.5, 0, 255), np.full(len(rgb), 255)))
    alphas = np.rint(np.array(alphas) * float(actor.get("illumination", 1.0)))
    shade = np.column_stack((np.tile([9, 13, 18], (len(tri), 1)), alphas))
    return (
        np.vstack([xyz, *shadow]),
        np.vstack([faces, tri]),
        np.vstack([colors, shade]).astype("u1"),
    )
