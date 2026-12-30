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
"""CPU front camera with Gaussian transmittance and per-ray textured actor meshes."""

from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import numpy as np
from PIL import Image

from .actor_render import _pose, signal_actors
from .cpu_view import PreviewScene
from .drive_render import Front, camera_pose
from .drive_ros import intrinsics
from .fleet import FLEET
from .roadblock import overlay
from .traffic_cars import NAMES, ROOT, geometry, pose, unit
from .weather import apply_camera

WIDTH, HEIGHT = 640, 512
SKY = np.array([0.49, 0.69, 0.91], dtype="f")


@dataclass
class Hit:
    actor: dict
    indices: np.ndarray
    face: np.ndarray
    depth: np.ndarray
    weights: np.ndarray
    rgba: np.ndarray
    shadow: tuple | None = None


def _shadow(scene, vertices, actor, eye, cam, K):
    """Trace a directional light from a local pavement receiver to the moving mesh."""
    from scipy.ndimage import gaussian_filter

    sun = np.array([-0.24, -0.56, 0.793])
    foot = vertices - (vertices[:, 2:3] - actor["z"]) * sun / sun[2]
    optical = (foot - eye) @ cam[:3, :3]
    p = optical @ K.T
    xy = p[:, :2] / np.maximum(p[:, 2:], 0.05)
    lo = np.floor(np.clip(xy.min(0) - 4, 0, [WIDTH, HEIGHT])).astype(int)
    hi = np.ceil(np.clip(xy.max(0) + 4, 0, [WIDTH, HEIGHT])).astype(int)
    if np.any(hi <= lo):
        return None
    x, y = lo
    w, h = hi - lo
    grid = np.mgrid[y : y + h, x : x + w].reshape(2, -1)
    uv = np.column_stack((grid[1] + 0.5, grid[0] + 0.5, np.ones(h * w)))
    inv = uv @ np.linalg.inv(K).T
    up = inv @ cam[2, :3]
    distance = (actor["z"] - eye[2]) / np.minimum(up, -1e-3)
    origins = distance[:, None] * inv + cam[2, :3] * 0.029
    rays = np.broadcast_to(sun @ cam[:3, :3], origins.shape)
    prim = scene.run(np.ascontiguousarray(origins, "f"), np.ascontiguousarray(rays, "f"))
    sigma = np.clip(K[0, 0] * 0.045 / max(1, np.median(distance)), 0.68, 3.6)
    mask = gaussian_filter((prim >= 0).reshape(h, w).astype("f"), sigma)
    return (slice(y, y + h), slice(x, x + w)), distance.reshape(h, w), mask


def _darken(rgb, depth, hits):
    coverage = np.zeros_like(depth)
    for hit in hits:
        if hit.shadow is None:
            continue
        region, distance, shadow = hit.shadow
        # Suppress receivers in front of street furniture and other static surfaces.
        z = depth[region]
        valid = (distance > 0) & (distance < 100) & (z > 0.88 * distance) & (z < 1.25 * distance)
        np.maximum(coverage[region], shadow * valid, out=coverage[region])
    exposure = 0.15 + 0.39 * np.clip((rgb.mean(2) - 0.18) / 0.34, 0, 1)
    return rgb * (1 - (coverage * exposure)[:, :, None]), int((coverage > 0.1).sum())


def _rays(actor, cam, K):
    """Trace four subpixel samples per mesh pixel and retain barycentric coordinates."""
    from embreex.mesh_construction import TriangleMesh
    from embreex.rtcore_scene import EmbreeScene

    eye = cam[:3, 3]
    fleet = actor.get("model") in NAMES
    if fleet:
        center = np.array([actor[k] for k in ("x", "y", "z")])
        if (center - eye) @ cam[:3, 2] < -actor["length"]:
            return None
        vertices, faces, palette = pose(actor, eye)
    else:
        vertices, faces, palette = _pose(actor)
    optical = (vertices - eye) @ cam[:3, :3]
    if optical[:, 2].max() <= 0.05:
        return None
    projected = optical @ K.T
    xy = projected[:, :2] / np.maximum(0.05, projected[:, 2:])
    x0, y0 = np.floor(np.clip(xy.min(0), 0, [WIDTH, HEIGHT])).astype(int)
    x1, y1 = np.ceil(np.clip(xy.max(0), 0, [WIDTH, HEIGHT])).astype(int)
    if x1 <= x0 or y1 <= y0:
        return None
    scene = EmbreeScene()
    mesh = TriangleMesh(scene, np.ascontiguousarray(optical, "f"), np.ascontiguousarray(faces, "i"))
    inv = np.linalg.inv(K).astype("f")
    pieces = []
    for lo in range(y0, y1, 40):
        yy, xx = np.mgrid[lo * 2 : min(lo + 40, y1) * 2, x0 * 2 : x1 * 2].reshape(2, -1)
        rays = (
            np.column_stack((xx * 0.5 + 0.25, yy * 0.5 + 0.25, np.ones(len(xx)))).astype("f")
            @ inv.T
        )
        result = scene.run(np.zeros_like(rays), rays, query="INTERSECT", output=True)
        hit = result["primID"] >= 0
        if not hit.any():
            continue
        x, y = xx[hit], yy[hit]
        idx = ((y // 2) * WIDTH + x // 2) * 4 + (y % 2) * 2 + x % 2
        u, v = result["u"][hit], result["v"][hit]
        pieces.append(
            (idx, result["primID"][hit], result["tfar"][hit], np.column_stack((1 - u - v, u, v)))
        )
    shadow = (
        _shadow(scene, vertices, actor, eye, cam, K)
        if pieces and actor.get("kind") != "signal"
        else None
    )
    del mesh
    if not pieces:
        return None
    idx, ids, z, w = map(np.concatenate, zip(*pieces, strict=True))
    return Hit(actor, idx, ids, z, w, palette[ids].astype("f") / 255, shadow)


@lru_cache(maxsize=4)
def _texture(name):
    if name not in NAMES or not FLEET[name]["atlas"]:
        raise ValueError("Missing fleet atlas")
    with Image.open(ROOT / (name + "-atlas.jpg")) as im:
        return np.asarray(im.convert("RGB"))


def _sample(tex, st):
    """Bilinear lookup of OBJ UVs, with V increasing from the lower edge."""
    h, w = tex.shape[:2]
    xy = np.clip(st * [w, -h] + [-0.5, h - 0.5], 0, [w - 1, h - 1])
    x, y = xy.astype(int).T
    dx, dy = (xy - np.floor(xy)).astype("f").T[:, :, None]
    right = np.minimum(x + 1, w - 1)
    down = np.minimum(y + 1, h - 1)
    return (
        (tex[y, x] * (1 - dx) + tex[y, right] * dx) * (1 - dy)
        + (tex[down, x] * (1 - dx) + tex[down, right] * dx) * dy
    ) / 255


def _paint(hit, cam, K, image):
    """Interpolate normals and UVs before lighting, including view-dependent reflections."""
    actor = hit.actor
    name = actor.get("model")
    if name not in NAMES:
        return 0
    eye = cam[:3, 3]
    center = np.array([actor[k] for k in ("x", "y", "z")])
    far = np.linalg.norm(center - eye) > FLEET[name]["lod"]
    verts, normals, mesh = geometry(actor, far=far)
    visible = hit.face < len(mesh["triangles"])
    ids = hit.face[visible]
    if not len(ids):
        return 0
    faces = mesh["triangles"][ids]
    bary = hit.weights[visible]

    def interp(values):
        return np.einsum("ijk,ij->ik", values[faces], bary)

    xyz = interp(verts)
    n = unit(interp(normals))
    v = unit(eye.astype("f") - xyz)
    nv = (n * v).sum(1, keepdims=True)
    n = np.where(nv < 0, -n, n)
    r = 2 * np.abs(nv) * n - v
    fr = (1 - np.abs(nv)) ** 4
    sun = np.array([-0.24, -0.56, 0.793], "f")
    key = (n @ sun).clip(0, 1)[:, None]
    spec = (r @ sun).clip(0, 1)[:, None] ** 70
    env = np.asarray(Image.fromarray(image).resize((72, 48)), "f") / 255
    u = ((np.arctan2(r[:, 1], r[:, 0]) / (2 * np.pi) + 0.5) * 72).astype(int) % 72
    j = np.clip(((0.52 - r[:, 2] * 0.74) * 48).astype(int), 0, 47)
    reflection = (
        0.55 * np.where(r[:, 2:3] > 0.2, [0.66, 0.78, 0.91], [0.19, 0.26, 0.23]) + 0.45 * env[j, u]
    )
    foot = (center - eye) @ cam[:3, :3] @ K.T
    light = 1.0
    if foot[2] > 0:
        x, y = (foot[:2] / foot[2] * [72 / WIDTH, 48 / HEIGHT]).astype(int)
        if 0 <= x < 72 and 0 <= y < 48:
            level = env[max(0, y - 1) : y + 2, max(0, x - 1) : x + 2].mean()
            light = 0.73 + 0.27 * np.clip((level * 255 - 39) / 102, 0, 1)
    m = mesh["material"][ids]
    base = mesh["rgb"][ids].astype("f") / 255
    textured = FLEET[name]["atlas"] and not far
    if textured:
        color = _sample(_texture(name), interp(mesh["uv"]))
        base[m != 12] = color[m != 12]
    paint = np.array(list(bytes.fromhex(actor["color"].lstrip("#")))) / 255
    if name == "suv":
        base[m == 0] *= paint / [0.659, 0.671, 0.69]
    else:
        base[m == 0] = paint
    ao = 0.65 + 0.35 * np.clip((xyz[:, 2:3] - actor["z"]) / 0.52, 0, 1)
    rgb = base * (0.56 + 0.20 * n[:, 2:3] + 0.48 * key) * ao
    metal = rgb * 0.38 + reflection * 0.68 + 0.18 + spec
    brake = actor.get("brake", False)
    for kind, col in [
        (0, rgb * (1 - 0.25 * fr) + reflection * (0.16 + 0.38 * fr) + spec * 0.65),
        (
            1,
            np.array([0.038, 0.061, 0.082])
            + reflection * (0.31 + 0.52 * fr + 0.24 * n[:, 2:3].clip(0))
            + spec * 0.45,
        ),
        (3, metal),
        (4, rgb * 0.72 + 0.28 + spec),
        (
            5,
            np.array([1.0, 0.06, 0.025] if brake else [0.36, 0.004, 0.007])
            + base * (0.18 if brake else 0.22)
            + spec * 0.18,
        ),
        (7, metal * 0.89),
        (8, base * 0.92),
        (9, rgb * 0.95 + reflection * (0.05 + 0.16 * fr) + spec * 0.32),
        (11, np.array([0.91, 0.45, 0.04]) + rgb * 0.12),
        (12, base),
    ]:
        rgb[m == kind] = col[m == kind]
    rgb[(m != 5) & (m != 12)] *= light
    hit.rgba[visible, :3] = rgb.clip(0, 1)
    hit.rgba[~visible, 3] *= light
    return len(ids) if textured else 0


def _closest(hits):
    """Resolve dynamic geometry front-to-back per ray before integrating static Gaussians."""
    gate = np.zeros((HEIGHT, WIDTH, 4), "f")
    owner = np.full(gate.size, -1, "i")
    z = gate.ravel()
    for i, hit in enumerate(hits):
        idx = hit.indices
        keep = (z[idx] == 0) | (hit.depth < z[idx])
        z[idx[keep]] = hit.depth[keep]
        owner[idx[keep]] = i
    for i, hit in enumerate(hits):
        keep = owner[hit.indices] == i
        hit.indices = hit.indices[keep]
        hit.face = hit.face[keep]
        hit.depth = hit.depth[keep]
        hit.weights = hit.weights[keep]
        hit.rgba = hit.rgba[keep]
    return gate


def _merge(static, corrected, prefix, depth, rgba):
    """Insert an opaque or translucent actor at its own measured optical depth."""
    t = 1 - prefix[:, 3:4]
    alpha = rgba[:, 3:4]
    raw = static[:, :3] + (1 - static[:, 3:4]) * SKY
    residual = corrected - raw
    # Only the static portion should receive the learned appearance correction.
    surface = prefix[:, :3] + t * rgba[:, :3] + (1 - t) * residual
    rgb = corrected * (1 - alpha) + surface * alpha
    z = (1 - alpha[:, 0]) * static[:, 4] + alpha[:, 0] * (prefix[:, 4] + t[:, 0] * depth)
    return rgb, z


class SynthesisFront(Front):
    """Drop-in CPU camera for a tile, compatible with Front.frame and record_drive."""

    def __init__(self, tile, temp):
        self.scene = PreviewScene(Path(tile) / "scene.ply", Path(temp))
        self.appearance = None
        file = Path(tile) / "appearance.npz"
        if file.exists():
            from .synthesis_appearance import load_appearance

            self.appearance = load_appearance(file)
        self.last = {}

    def frame(self, state):
        cam = camera_pose(state)
        K = intrinsics(WIDTH, HEIGHT)
        actors = list(state.get("actors") or [])
        if state.get("signal"):
            actors.extend(signal_actors(state["signal"]))
        hits = [h for a in actors if (h := _rays(a, cam, K)) is not None]
        gate = _closest(hits)
        static, prefix = self.scene.layers(cam, K, gate)
        rgb = (static[:, :, :3] + (1 - static[:, :, 3:4]) * SKY).clip(0, 1)
        if self.appearance is not None:
            rgb = self.appearance.apply_frame(rgb, static[:, :, 3], static[:, :, 4])
        background = (rgb * 255 + 0.5).astype("u1")
        depth = static[:, :, 4].copy()
        rgb, shadow_count = _darken(rgb, depth, hits)
        count = partial = texture = clipped = 0
        if hits:
            d_rgb = np.zeros_like(rgb, order="C").reshape(-1, 3)
            d_z = np.zeros_like(depth).reshape(-1)
            for hit in hits:
                if len(hit.indices) == 0:
                    continue
                texture += _paint(hit, cam, K, background)
                ids = hit.indices // 4
                base = static.reshape(-1, 5)[ids]
                color = rgb.reshape(-1, 3)[ids]
                front = prefix.reshape(-1, 5)[hit.indices]
                final, z = _merge(base, color, front, hit.depth, hit.rgba)
                np.add.at(d_rgb, ids, (final - color) * 0.25)
                np.add.at(d_z, ids, (z - base[:, 4]) * 0.25)
                count += len(ids)
                partial += int(np.sum((front[:, 3] > 0.05) & (front[:, 3] < 0.95)))
                clipped += int(np.sum(front[:, 3] >= 0.95))
            from scipy.ndimage import gaussian_filter

            rgb = rgb + gaussian_filter(d_rgb.reshape(rgb.shape), (0.49, 0.49, 0.0))
            depth += d_z.reshape(depth.shape)
        self.last = {
            "mesh_rays": count,
            "shadow_pixels": shadow_count,
            "partial_rays": partial,
            "occluded_rays": clipped,
            "atlas_rays": texture,
            "appearance": self.appearance is not None,
        }
        image = (rgb.clip(0, 1) * 255 + 0.5).astype("u1")
        if state.get("barrier"):
            image = overlay(image, cam, K, state["barrier"], depth)
        return apply_camera(image, depth, state, cam, K)
