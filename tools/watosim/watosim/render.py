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
"""Deterministic CPU pinhole cameras, without a display or graphics driver."""

from __future__ import annotations

from itertools import product
from math import cos, radians, sin, tan
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from .splats import GaussianCloud
from .types import Body, Pose

# x forward, y left, height above pavement, yaw (degrees), downward pitch (degrees).
CAMERA_MOUNTS = {
    "front": (0.85, 0.0, 1.8, 0.0, 4.0),
    "front_left": (0.65, 0.4, 1.8, 60.0, 4.0),
    "front_right": (0.65, -0.4, 1.8, -60.0, 4.0),
    "rear": (-0.85, 0.0, 1.8, 180.0, 4.0),
    "rear_left": (-0.65, 0.4, 1.8, 120.0, 4.0),
    "rear_right": (-0.65, -0.4, 1.8, -120.0, 4.0),
}
VIEWS = tuple(CAMERA_MOUNTS)
_MOUNTS = {**CAMERA_MOUNTS, "chase": (-7.5, 0.0, 4.2, 0.0, 17.0)}
HORIZONTAL_FOV_DEG = 90.0
_NEAR = 0.08
_CORNERS = np.array(list(product((0.0, 1.0), repeat=3)))


def _yaw(angle):
    c, s = cos(angle), sin(angle)
    return np.array(((c, -s, 0), (s, c, 0), (0, 0, 1)))


def align_recording(path, spawn: Pose):
    """Map the first captured body frame onto the simulated spawn pose."""
    import json

    records = json.loads(Path(path).read_text()).get("frames", [])
    if not records or "T_world_from_body" not in records[0]:
        raise ValueError("Extract a new log_scene manifest containing T_world_from_body")
    recorded = np.asarray(records[0]["T_world_from_body"], dtype=np.float64)
    if (
        recorded.shape != (4, 4)
        or not np.isfinite(recorded).all()
        or not np.allclose(recorded[3], [0, 0, 0, 1])
        or not np.allclose(recorded[:3, :3].T @ recorded[:3, :3], np.eye(3), atol=1e-5)
        or np.linalg.det(recorded[:3, :3]) < 0
    ):
        raise ValueError("Expected a rigid recorded body transform")
    initial = np.eye(4)
    initial[:3, :3] = _yaw(spawn.yaw)
    initial[:2, 3] = [spawn.x, spawn.y]
    return initial @ np.linalg.inv(recorded)


def _extrinsic(view: str) -> np.ndarray:
    if view not in _MOUNTS:
        raise ValueError(f"Unknown view {view!r}. Choose from {', '.join(_MOUNTS)}")
    x, y, z, yaw, pitch = _MOUNTS[view]
    c, s = cos(radians(pitch)), sin(radians(pitch))
    transform = np.eye(4)
    # Optical frame columns in vehicle coordinates: right, down, forward.
    transform[:3, :3] = _yaw(radians(yaw)) @ ((0, -s, c), (-1, 0, 0), (0, -c, -s))
    transform[:3, 3] = (x, y, z)
    return transform


def _strip(line, left, right, dash=False):
    """Mitered pavement ribbons. Divide by arc length so dash spacing is metric."""
    points = np.asarray(line, dtype=float)
    if len(points) < 2:
        return np.empty((0, 4, 3))
    if points.ndim != 2 or points.shape[1] != 2 or not np.isfinite(points).all():
        raise ValueError("Expected finite XY points")
    points = points[np.r_[True, np.linalg.norm(np.diff(points, axis=0), axis=1) > 1e-6]]
    if len(points) < 2:
        return np.empty((0, 4, 3))
    if dash:
        distance = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
        samples = np.union1d(distance, np.arange(0, distance[-1], 3.0))
        samples = samples[np.r_[True, np.diff(samples) > 1e-6]]
        points = np.column_stack([np.interp(samples, distance, axis) for axis in points.T])
    tangents = np.diff(points, axis=0)
    tangents /= np.linalg.norm(tangents, axis=1, keepdims=True)
    normals = np.column_stack((-tangents[:, 1], tangents[:, 0]))
    before = np.vstack((normals[0], normals))
    after = np.vstack((normals, normals[-1]))
    if np.linalg.norm(points[0] - points[-1]) < 1e-6:
        before[0], after[-1] = normals[-1], normals[0]
    offsets = (before + after) / np.maximum(0.5, 1 + (before * after).sum(axis=1, keepdims=True))
    a, b = points + left * offsets, points + right * offsets
    quads = np.stack((a[:-1], a[1:], b[1:], b[:-1]), axis=1)
    if dash:
        quads = quads[((samples[:-1] + samples[1:]) * 0.5 % 6) < 3]
    return np.pad(quads, ((0, 0), (0, 0), (0, 1)))


def _near_clip(polygon):
    """Clip a convex camera-space polygon before dividing by depth."""
    out = []
    prev = polygon[-1]
    for cur in polygon:
        if (prev[2] < _NEAR) != (cur[2] < _NEAR):
            out.append(prev + (cur - prev) * ((_NEAR - prev[2]) / (cur[2] - prev[2])))
        if cur[2] >= _NEAR:
            out.append(cur)
        prev = cur
    return np.asarray(out)


def _draw_flat(draw, quads, color, origin, world_from_optical, focal, principal):
    # Only draw coplanar road paint here. The flat ground has one analytical
    # depth per image row, so traffic and splats can occlude all these layers.
    optical = (quads - origin) @ world_from_optical
    z = optical[:, :, 2]
    # Fast frustum rejection keeps long polylines cheap to draw.
    extent = z[:, :, None] * ((principal + 1) / focal)
    # Reject only when every vertex is outside the same frustum plane.
    inside = ((optical[:, :, :2] - extent).min(axis=1) <= 0).all(axis=1)
    inside &= ((optical[:, :, :2] + extent).max(axis=1) >= 0).all(axis=1)
    for poly in optical[inside & (z.max(axis=1) >= _NEAR)]:
        if poly[:, 2].min() < _NEAR:
            poly = _near_clip(poly)
        if len(poly) >= 3:
            xy = poly[:, :2] * (focal / poly[:, 2:3]) + principal
            draw.polygon(np.rint(xy).clip(-1e7, 1e7).reshape(-1).tolist(), fill=color)


def _model(body: Body, ego=False):
    """A rigid model made of local boxes contained in the actor dimensions."""
    tire = (32, 39, 44)
    glass = (55, 81, 101)
    skin = (210, 149, 109)
    parts = []

    def part(x0, y0, z0, x1, y1, z1, color):
        parts.append(((x0, y0, z0), (x1, y1, z1), color))

    if body.kind == "cyclist":
        for x in (-0.35, 0.35):
            part(x - 0.15, -0.08, 0, x + 0.15, 0.08, 0.34, tire)
        part(-0.35, -0.1, 0.21, 0.35, 0.1, 0.41, (224, 77, 34))
        part(-0.07, -0.22, 0.20, 0.06, 0.22, 0.52, tire)
        part(-0.12, -0.37, 0.46, 0.14, 0.37, 0.81, (247, 157, 34))
        part(0.12, -0.50, 0.57, 0.30, 0.50, 0.66, skin)
        part(0.01, -0.21, 0.80, 0.18, 0.21, 0.93, skin)
        part(-0.01, -0.26, 0.90, 0.19, 0.26, 1, (251, 223, 80))
    elif body.kind == "pedestrian":
        for y in (-0.22, 0.22):
            part(-0.22, y - 0.12, 0, 0.22, y + 0.12, 0.47, tire)
        part(-0.33, -0.49, 0.40, 0.33, 0.49, 0.82, (220, 74, 69))
        part(-0.23, -0.22, 0.82, 0.23, 0.22, 0.98, skin)
        part(-0.25, -0.24, 0.96, 0.16, 0.24, 1, (76, 51, 37))
    else:
        van = body.kind == "van"
        paint = (237, 240, 246) if ego else ((235, 171, 80) if van else (56, 132, 183))
        part(-0.494, -0.49, 0.13, 0.494, 0.49, 0.58, paint)
        part(-0.5, -0.48, 0.12, 0.5, 0.48, 0.19, tire)
        part(-0.46, -0.46, 0.58, 0.24 if not van else 0.42, 0.46, 0.94, glass)
        part(-0.46, -0.46, 0.93, 0.24 if not van else 0.42, 0.46, 1, paint)
        if van:
            part(-0.48, -0.48, 0.58, 0.10, 0.48, 0.98, paint)
            for y in (-0.21, 0.21):
                part(-0.482, y - 0.18, 0.64, -0.479, y + 0.18, 0.89, glass)
        part(-0.5, -0.16, 0.26, -0.495, 0.16, 0.38, (239, 240, 215))
        for s in (-1, 1):
            for x in (-0.315, 0.315):
                part(x - 0.084, s * 0.43 - 0.07, 0, x + 0.084, s * 0.43 + 0.07, 0.33, tire)
            part(-0.5, s * 0.38 - 0.085, 0.41, -0.494, s * 0.38 + 0.085, 0.54, (246, 57, 42))
            part(0.494, s * 0.35 - 0.10, 0.43, 0.5, s * 0.35 + 0.10, 0.54, (255, 250, 209))
            part(-0.09, s * 0.45 - 0.02, 0.58, -0.05, s * 0.45 + 0.02, 0.94, paint)
        if ego:
            part(-0.2, -0.17, 0.99, -0.08, 0.17, 1.06, (74, 87, 103))
    dims = np.array((body.length, body.width, body.height))
    if not np.isfinite(dims).all() or (dims <= 0).any():
        raise ValueError("Body dimensions must be finite and positive")
    lo, hi, rgb = (np.asarray(a) for a in zip(*parts, strict=False))
    return (
        np.array((body.pose.x, body.pose.y, 0.0)),
        _yaw(body.pose.yaw),
        lo * dims,
        hi * dims,
        rgb,
    )


def _draw_actor(model, origin, world_from_optical, image, depth, xs, ys, focal, principal):
    """Ray-box intersection on projected rectangles with an optical z-buffer."""
    anchor, basis, low, high, colors = model
    local_origin = (origin - anchor) @ basis
    local_from_optical = basis.T @ world_from_optical
    corners = low[:, None, :] + _CORNERS * (high - low)[:, None, :]
    optical = (corners - local_origin) @ local_from_optical
    z = optical[:, :, 2]
    if z.max() < _NEAR:
        return
    h, w = depth.shape
    projected = optical[:, :, :2] * (focal / np.maximum(_NEAR, z[:, :, None])) + principal
    lower = projected.min(axis=1)
    upper = projected.max(axis=1)
    # A box crossing the near plane needs a conservative screen rectangle.
    lower[z.min(axis=1) < _NEAR] = 0
    upper[z.min(axis=1) < _NEAR] = (w, h)
    valid = (z.max(axis=1) >= _NEAR) & (upper >= 0).all(axis=1) & (lower < (w, h)).all(axis=1)
    for i in np.flatnonzero(valid):
        x0, y0 = np.maximum(0, lower[i]).astype(int)
        x1, y1 = np.minimum((w, h), upper[i] + 1).astype(int)
        enter, leave = _NEAR, np.inf
        shade = 1.0
        for j, light in enumerate((0.92, 0.78, 1.05)):
            a, b, c = local_from_optical[j].astype(np.float32)
            direction = a * xs[None, x0:x1] + b * ys[y0:y1, None] + c
            inv = 1 / np.where(abs(direction) < 1e-9, 1e-9, direction)
            t0 = np.float32(low[i, j] - local_origin[j]) * inv
            t1 = np.float32(high[i, j] - local_origin[j]) * inv
            front = np.minimum(t0, t1)
            shade = np.where(front > enter, light, shade)
            enter = np.maximum(enter, front)
            leave = np.minimum(leave, np.maximum(t0, t1))
        zbuf = depth[y0:y1, x0:x1]
        hit = (leave >= enter) & (enter < zbuf)
        if hit.any():
            zbuf[hit] = enter[hit]
            image[y0:y1, x0:x1][hit] = np.clip(shade[hit, None] * colors[i], 0, 255)


class CameraRig:
    """Six simultaneous optical sensors and one optional chase camera."""

    def __init__(
        self, splat_path: str | None = None, width=320, height=180, *, world_from_ply=None
    ):
        if not all(isinstance(n, int) and n > 0 for n in (width, height)):
            raise ValueError("Positive integer camera dimensions required")
        self.width, self.height = width, height
        self._f = width / (2 * tan(radians(HORIZONTAL_FOV_DEG) / 2))
        self._center = np.array(((width - 1) / 2, (height - 1) / 2))
        self._x = ((np.arange(width) - self._center[0]) / self._f).astype(np.float32)
        self._y = ((np.arange(height) - self._center[1]) / self._f).astype(np.float32)
        self._cloud = (
            GaussianCloud.read(splat_path, world_from_ply) if splat_path is not None else None
        )

    def calibration(self, view="front"):
        """Return intrinsics and optical-to-body extrinsics in JSON-compatible form."""
        cx, cy = self._center.tolist()
        return {
            "width": self.width,
            "height": self.height,
            "K": [[self._f, 0.0, cx], [0.0, self._f, cy], [0.0, 0.0, 1.0]],
            "D": [0.0] * 5,
            "T_body_from_camera": _extrinsic(view).tolist(),
        }

    def _base(self, rotation, origin):
        # Optical rays use [x, y, 1]. With zero roll the horizon is horizontal.
        dz = rotation[2, 1] * self._y + rotation[2, 2]
        ground = dz < 0
        distances = np.full(self.height, np.inf, dtype=np.float32)
        distances[ground] = -origin[2] / dz[ground]
        depth = np.broadcast_to(distances[:, None], (self.height, self.width)).copy()
        t = np.clip(dz[:, None] / 0.52, 0, 1)
        sky = (1 - t) * (221, 236, 242) + t * (102, 169, 217)
        haze = np.clip((distances[:, None] - 12) / 110, 0, 1)
        grass = (1 - haze) * (110, 142, 94) + haze * (169, 190, 161)
        rows = np.where(ground[:, None], grass, sky).astype(np.uint8)
        pixels = np.broadcast_to(rows[:, None, :], (self.height, self.width, 3)).copy()
        return Image.fromarray(pixels), depth

    def capture(
        self,
        ego: Pose,
        bodies: tuple[Body, ...],
        centerline: tuple[tuple[float, float], ...],
        views: tuple[str, ...] = ("front",),
        *,
        path=None,
    ) -> dict[str, np.ndarray]:
        """Capture RGB observations. A planned path is visible only in chase."""
        return self._render(ego, bodies, centerline, views, path)[0]

    def capture_rgbd(self, ego: Pose, bodies: tuple[Body, ...], centerline, view="front"):
        """Return RGB and opaque optical-axis depth in metres, with zero for sky."""
        if self._cloud is not None:
            raise ValueError("RGB-D requires opaque geometry. Splats have no surface depth.")
        if view not in VIEWS:
            raise ValueError("Choose an optical sensor view for RGB-D")
        images, depths = self._render(ego, bodies, centerline, (view,), None)
        depth = depths[view]
        depth[~np.isfinite(depth)] = 0.0
        return images[view], depth

    def _render(self, ego, bodies, centerline, views, path):
        mounts = {name: _extrinsic(name) for name in views}
        base = _yaw(ego.yaw)
        position = np.array((ego.x, ego.y, 0.0))
        layers = [
            (_strip(centerline, 2.05, -2.05), (123, 125, 120)),
            (_strip(centerline, 1.85, -1.85), (74, 80, 87)),
            (_strip(centerline, 1.80, 1.70, dash=True), (255, 209, 94)),
            (_strip(centerline, -1.70, -1.80), (241, 243, 235)),
        ]
        models = [_model(body) for body in sorted(bodies, key=lambda b: b.id)]
        chase = "chase" in mounts
        plan = _strip(path, 0.075, -0.075) if chase and path is not None else None
        if chase:
            car = _model(Body("ego", "car", ego, 4.14, 1.8, 1.6), ego=True)
        output = {}
        depths = {}
        for name, mount in mounts.items():
            rotation = base @ mount[:3, :3]
            origin = position + base @ mount[:3, 3]
            canvas, depth = self._base(rotation, origin)
            draw = ImageDraw.Draw(canvas)
            for quads, rgb in layers:
                _draw_flat(draw, quads, rgb, origin, rotation, self._f, self._center)
            if name == "chase" and plan is not None:
                _draw_flat(draw, plan, (38, 235, 226), origin, rotation, self._f, self._center)
            image = np.array(canvas)
            for model in models + [car] if name == "chase" else models:
                _draw_actor(
                    model, origin, rotation, image, depth, self._x, self._y, self._f, self._center
                )
            if self._cloud is not None:
                self._cloud.composite(image, depth, origin, rotation.T, self._f, _NEAR)
            output[name] = image
            depths[name] = depth
        return output, depths

    @staticmethod
    def save_png(images: dict[str, np.ndarray], directory: str | Path) -> dict[str, Path]:
        """Write one lossless PNG per named view."""
        target = Path(directory)
        target.mkdir(parents=True, exist_ok=True)
        files = {}
        for name, image in images.items():
            if name not in _MOUNTS:
                raise ValueError(f"Unknown view {name!r}")
            files[name] = target / f"{name}.png"
            Image.fromarray(image).save(files[name])
        return files
