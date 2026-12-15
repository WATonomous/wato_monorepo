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
"""Traffic compositing, walking poses and the legacy sedan for v0.6 traces.

Local metres, +X forward, +Y left, +Z up. The observer and sensor share geometry
and material colours. The optical renderer tests against expected scene depth.
"""

import base64
import json
from functools import lru_cache
from math import cos, pi, sin, sqrt

import numpy as np
from PIL import Image

PAINT = -1
BLACK = 0x161C22
STEEL = 0x9CAAB4
GLASS = 0x263847


class _Mesh:
    def __init__(self):
        self.xyz = []
        self.faces = []

    def panel(self, vertices, material, *, lit=True, alpha=255):
        start = len(self.xyz)
        self.xyz.extend(vertices)
        for i in range(1, len(vertices) - 1):
            self.faces.append((start, start + i, start + i + 1, material, lit, alpha))

    def loft(self, rings, materials, *, closed=True, cap=True):
        """Stitch equally sampled cross-sections. Shared vertices keep gait frames compact."""
        n = len(rings[0])
        start = len(self.xyz)
        for row, ring in enumerate(rings):
            self.xyz.extend(ring)
            if row:
                mat = materials[row - 1] if isinstance(materials, list) else materials
                for j in range(n if closed else n - 1):
                    a = start + (row - 1) * n + j
                    b = start + (row - 1) * n + (j + 1) % n
                    self.faces.extend(((a, a + n, b + n, mat, 1, 255), (a, b + n, b, mat, 1, 255)))
        if cap:
            self.panel(rings[0], materials[0] if isinstance(materials, list) else materials)
            self.panel(rings[-1][::-1], materials[-1] if isinstance(materials, list) else materials)

    def oval(self, center, radii, mat, n=8):
        x, y, z = center
        rx, ry, rz = radii
        self.loft(
            [
                [(x + rx * scale * cos(a), y - ry * scale * sin(a), z + rz * h) for a in _angles(n)]
                for h, scale in ((-1, 0.35), (-0.52, 0.85), (0.13, 1), (0.74, 0.74), (1, 0.33))
            ],
            mat,
        )

    def shade(self, x, y, rx, ry):
        # Graduated contact patch on the ground plane, feathered at the outer edge.
        for i in range(12):
            r = 1 - i * 0.045
            self.panel(
                [
                    (x + r * rx * cos(a), y + r * ry * sin(a), -0.012 + i * 0.001)
                    for a in _angles(20)
                ],
                0x070B10,
                lit=False,
                alpha=5 + 14 * i,
            )

    def materials(self):
        """Bake soft directional lighting into a tint multiplier and an RGB offset."""
        f = np.asarray(self.faces)
        a, b, c = np.asarray(self.xyz)[f[:, :3]].transpose(1, 0, 2)
        normal = np.cross(b - a, c - a)
        normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-12)
        light = 0.70 + 0.18 * normal[:, 2] + 0.30 * np.maximum(0, normal @ [-0.48, -0.52, 0.71])
        light = np.where(f[:, 4], light, 1.0)
        tint = f[:, 3] == PAINT
        rgb = (f[:, 3, None] >> [16, 8, 0]) & 255
        # Broad diffuse reflections from the sky on the upper bodywork.
        sky = np.maximum(0, normal[:, 2, None]) ** 3 * np.array([24, 28, 33])
        base = np.where(tint[:, None], sky, rgb * light[:, None])
        return np.column_stack(
            [f[:, :3], np.where(tint, np.rint(light * 256), 0), np.rint(base), f[:, 5]]
        ).astype(int)


def _angles(n):
    return [2 * pi * i / n for i in range(n)]


def _wheel(m, x, side):
    def rim(y, r):
        return [(x + r * cos(a), side * y, 0.329 + r * sin(a)) for a in _angles(20)]

    m.loft(
        [
            rim(0.65, 0.305),
            rim(0.672, 0.329),
            rim(0.846, 0.329),
            rim(0.87, 0.299),
            rim(0.875, 0.229),
            rim(0.878, 0.209),
            rim(0.879, 0.19),
        ],
        [BLACK, 0x212328, 0x292A2C, 0x17191D, STEEL, 0x46515B],
    )
    for a in _angles(5):
        m.panel(
            [
                (x + r * cos(a + d), side * 0.882, 0.329 + r * sin(a + d))
                for r, d in ((0.035, -0.35), (0.20, -0.13), (0.20, 0.13), (0.035, 0.35))
            ],
            0xC9D1D5,
            lit=False,
        )
    m.panel(rim(0.885, 0.055), 0xA3B1B9, lit=False)
    m.panel(rim(0.887, 0.03), BLACK, lit=False)


def _sedan():
    m = _Mesh()
    m.shade(-0.13, 0.12, 2.82, 1.36)
    # The cross-sections retreat into each wheel arch below the shoulder line.
    xs = [-2.21, -2.17, -2.07, -1.94, -1.73, -0.95, 0, 0.95, 1.73, 1.94, 2.08, 2.17, 2.21]
    for axle in (-1.34, 1.34):
        xs.extend(axle + 0.37 * cos(i * pi / 10) for i in range(11))
    sections = []
    for x in sorted(xs):
        u = abs(x)
        w = np.interp(
            u, [0, 1.8, 1.94, 2.07, 2.17, 2.21], [0.875, 0.874, 0.861, 0.826, 0.757, 0.64]
        )
        h = np.interp(
            x, [-2.21, -2.1, -1.7, 1.15, 1.94, 2.21], [0.836, 0.918, 0.93, 0.877, 0.813, 0.73]
        )
        offset = u - 1.34
        bottom = 0.329 + sqrt(max(0, 0.37**2 - offset**2)) if abs(offset) < 0.371 else 0.195
        side = [
            (x, 0.88 * w, h - 0.012),
            (x, 0.968 * w, h - 0.057),
            (x, w, h - 0.103),
            (x, 0.997 * w, 0.78 * (h - 0.13) + 0.22 * bottom),
            (x, 0.963 * w, bottom),
            (x, 0.76 * w, bottom - 0.004),
            (x, 0.73 * w, 0.155),
        ]
        sections.append([(x, 0, h + 0.008), *side, *[(x, -y, z) for x, y, z in reversed(side)]])
    m.loft(sections, PAINT)

    # Raked glasshouse with a crown, contrasting B pillars and satin trim.
    def cabin(x, y, z, half):
        return [(x, -y * half, z), (x, y * half, z)]

    for end in (-1, 1):
        rear = end < 0
        x0, x1 = (-1.695, -0.884) if rear else (1.19, 0.385)
        h0 = 0.924 if rear else 0.888

        def plane(t, w, x0=x0, x1=x1, h0=h0):
            x = x0 + (x1 - x0) * t
            return cabin(x, 0.819 - 0.169 * t, h0 + (1.431 - h0) * t, w)

        m.loft([plane(0, 1), plane(1, 1)], PAINT, closed=False, cap=False)
        for start, stop, mat in (
            (0.048, 0.44, 0x2A3945),
            (0.44, 0.84, 0x354956),
            (0.84, 0.963, GLASS),
        ):
            a, b = plane(start, 0.923), plane(stop, 0.923)
            m.panel([(x + end * 0.006, y, z + 0.004) for x, y, z in (*a, *b[::-1])], mat, lit=False)
    roof = []
    for x, h in ((-0.884, 1.431), (-0.72, 1.473), (-0.27, 1.5), (0.225, 1.48), (0.385, 1.431)):
        roof.append(
            [(x, y, h - (h - 1.431) * (y / 0.65) ** 4) for y in (-0.65, -0.56, 0, 0.56, 0.65)]
        )
    m.loft(roof, PAINT, closed=False, cap=False)
    for side in (-1, 1):
        for axle in (-1.34, 1.34):
            _wheel(m, axle, side)

        def window(points, material, offset=0, side=side):
            m.panel(
                [(x, side * (0.827 - 0.177 * t + offset), 0.89 + 0.541 * t) for x, t in points],
                material,
                lit=False,
            )

        window([(-1.71, 0), (-0.884, 1), (0.385, 1), (1.19, 0)], PAINT)
        window([(-1.50, 0.063), (-0.81, 0.943), (0.357, 0.943), (1.075, 0.063)], BLACK, 0.009)
        for left, top, tip, right in (
            (-1.393, -0.791, -0.242, -0.255),
            (-0.174, -0.164, 0.303, 1.006),
        ):
            window([(left, 0.108), (top, 0.877), (tip, 0.877), (right, 0.108)], GLASS, 0.014)
            # A cooler band of reflected sky along the tops of the windows.
            window(
                [
                    (0.3 * left + 0.7 * top, 0.646),
                    (top, 0.877),
                    (tip, 0.877),
                    (0.3 * right + 0.7 * tip, 0.646),
                ],
                0x364B5D,
                0.016,
            )
        window([(-1.5, 0.055), (1.07, 0.055), (1.079, 0.084), (-1.5, 0.084)], STEEL, 0.016)
        m.panel(
            [
                (x, side * 0.861, z)
                for x, z in ((-0.94, 0.17), (0.94, 0.17), (0.94, 0.23), (-0.94, 0.23))
            ],
            0x29313A,
            lit=False,
        )
        for x in (-0.215, 0.898):
            m.panel(
                [
                    (u, side * y, z)
                    for u, y, z in (
                        (x, 0.852, 0.23),
                        (x + 0.006, 0.852, 0.23),
                        (x + 0.006, 0.881, 0.795),
                        (x, 0.881, 0.795),
                    )
                ],
                BLACK,
                lit=False,
            )
        for x in (-1.09, -0.125):
            m.oval((x, side * 0.873, 0.753), (0.087, 0.012, 0.014), STEEL, 6)
        m.oval((0.838, side * 0.858, 0.975), (0.12, 0.052, 0.052), BLACK)
        m.oval((0.83, side * 0.86, 0.992), (0.115, 0.05, 0.034), PAINT)
        for end in (-1, 1):
            # Wrap each light around the rounded front or rear corner.
            h = 0.675 if end < 0 else 0.571
            for y0, y1, x0, x1 in (
                (0.31, 0.644, 2.218, 2.218),
                (0.644, 0.753, 2.218, 2.18),
                (0.753, 0.826, 2.18, 2.089),
                (0.826, 0.869, 2.089, 1.93),
            ):
                for lo, hi, color in (
                    (0, 0.136, 0x931F28 if end < 0 else 0x96B4C6),
                    (0.054, 0.093, 0xFF3837 if end < 0 else 0xFCFDEE),
                ):
                    m.panel(
                        [
                            (
                                end * (x + lo * 0.055),
                                side * (y + lo * 0.055),
                                h + z + 0.073 * (y - 0.31),
                            )
                            for x, y, z in ((x0, y0, lo), (x1, y1, lo), (x1, y1, hi), (x0, y0, hi))
                        ],
                        color,
                        lit=False,
                    )

    def trim(end, w, bottom, top, material, offset=0):
        m.panel(
            [
                (end * (2.216 + offset), y, z)
                for y, z in ((-w, bottom), (w, bottom), (w, top), (-w, top))
            ],
            material,
            lit=False,
        )

    trim(-1, 0.635, 0.172, 0.285, BLACK)
    trim(-1, 0.535, 0.628, 0.654, STEEL)
    trim(-1, 0.135, 0.737, 0.767, STEEL)
    trim(1, 0.59, 0.205, 0.401, BLACK)
    trim(1, 0.309, 0.505, 0.681, BLACK)
    for z in (0.241, 0.293, 0.343, 0.547, 0.595, 0.64):
        trim(1, 0.54 if z < 0.4 else 0.282, z, z + 0.01, 0x49515B, 0.003)
    for end in (-1, 1):
        h = 0.42 if end < 0 else 0.371
        trim(end, 0.212, h - 0.015, h + 0.152, BLACK, 0.006)
        trim(end, 0.192, h, h + 0.133, 0xE1E5E2, 0.009)
        trim(end, 0.131, h + 0.046, h + 0.084, 0x48668E, 0.012)
    return m


def _signal(phase):
    """Positive local X points toward approaching traffic."""
    m = _Mesh()

    def post(z0, z1, r, material):
        m.loft([[(r * cos(a), -r * sin(a), z) for a in _angles(12)] for z in [z0, z1]], material)

    post(0, 0.25, 0.126, 0x515D64)
    post(0.24, 3.92, 0.065, 0x949896)
    for z in [0.27, 1.05, 1.12, 1.29, 2.18, 3.91]:
        post(z, z + 0.05, 0.076, 0x445056)

    def box(x0, x1, y0, y1, z0, z1, mat):
        m.loft([[(x, y0, z0), (x, y0, z1), (x, y1, z1), (x, y1, z0)] for x in [x0, x1]], mat)

    box(0.065, 0.3, -0.258, 0.258, 2.49, 3.974, 0x222A2C)
    box(0.296, 0.313, -0.25, 0.25, 2.51, 3.962, 0xECB432)
    box(0.312, 0.323, -0.212, 0.212, 2.542, 3.924, 0x2B3030)
    for i, (mode, color) in enumerate(
        [("red", 0xFF281B), ("yellow", 0xFFB400), ("green", 0x00F598)]
    ):
        h = 3.68 - i * 0.45
        m.loft(
            [
                [(x, 0.172 * sin(a), h + 0.172 * cos(a)) for a in _angles(24)]
                for x in [0.315, 0.348]
            ],
            0x111817,
        )
        m.panel(
            [(0.35, 0.145 * sin(a), h + 0.145 * cos(a)) for a in _angles(24)],
            color if phase == mode else 0x1D2525,
            lit=False,
        )
        m.loft(
            [
                [(x, 0.17 * sin(a), h + 0.17 * cos(a)) for a in np.linspace(-1.7, 1.7, 16)]
                for x in [0.32, 0.497]
            ],
            0x252924,
            closed=False,
            cap=False,
        )
    m.shade(0.09, 0.1, 0.233, 0.156)
    return np.asarray([m.xyz]), m.materials(), np.ones(3)


def signal_actors(signal):
    """Map a phase snapshot to stable render-only instances, never to LiDAR truth."""
    if not signal:
        return []
    key = "signal_" + signal["phase"]
    actors = [
        {
            "kind": key,
            "model": key,
            "x": signal["x"],
            "y": signal["y"],
            "z": signal["z"],
            "yaw": signal["yaw"],
            "length": 1.0,
            "width": 1.0,
            "height": 1.0,
            "color": "#ffffff",
            "phase": 0.0,
        }
    ]
    if all(k in signal for k in ("stop_x", "stop_y", "stop_z")):
        actors.append(
            dict(
                actors[0],
                kind="stop_bar",
                model="stop_bar",
                x=signal["stop_x"],
                y=signal["stop_y"],
                z=signal["stop_z"],
            )
        )
    return actors


@lru_cache(maxsize=8)
def _model(kind):
    if kind == "car":
        base = _sedan()
        frames = [base.xyz]
        size = [4.456, 1.82, 1.5]  # Includes the front and rear plate trim.
    elif kind in ("pedestrian", "commuter"):
        from .walker_asset import walker_model

        return walker_model(kind == "commuter")
    elif kind == "cyclist":
        from .cycle_asset import cycle_model

        return cycle_model()[:3]
    elif kind.startswith("signal_") and kind[7:] in ("red", "yellow", "green"):
        return _signal(kind[7:])
    elif kind == "stop_bar":
        mark = _Mesh()
        mark.panel(
            [(-0.17, -1.52, 0.03), (0.17, -1.52, 0.03), (0.17, 1.52, 0.03), (-0.17, 1.52, 0.03)],
            0xECEADB,
            lit=False,
            alpha=222,
        )
        return np.asarray([mark.xyz]), mark.materials(), np.ones(3)
    else:
        raise ValueError(f"Unsupported traffic actor: {kind!r}")
    return np.round(np.asarray(frames), 5), base.materials(), np.asarray(size)


@lru_cache(maxsize=2)
def mesh_bytes(*, compact=False) -> bytes:
    """JSON mesh library. Vertex frame zero is rest, remaining frames form a loop."""
    assets = {}
    # The viewer uses compact=True. Preserve the two original JSON shapes for saved traces.
    for kind in () if compact else ("car", "pedestrian"):
        frames, faces, size = _model(kind)
        assets[kind] = {
            "size": size.tolist(),
            "frames": frames.reshape(len(frames), -1).tolist(),
            "faces": faces.ravel().tolist(),
        }
    encoded = ("commuter", "cyclist", "signal_red", "signal_green", "signal_yellow", "stop_bar")
    if compact:
        encoded += ("pedestrian",)
    for kind in encoded:
        frames, faces, size = _model(kind)
        # Quantize to 0.2 mm. Transmit a single copy of vertices constant across all poses.
        fixed = np.rint(frames * 5000).astype("<i2")
        changed = np.any(fixed != fixed[0], axis=(0, 2))

        def pack(points):
            return base64.b64encode(points.tobytes()).decode("ascii")

        assets[kind] = {
            "size": size.tolist(),
            "frameCount": len(frames),
            "rest": pack(fixed[0]),
            "changed": pack(np.where(changed)[0].astype("<i2")),
            "motion": pack(fixed[1:, changed]),
            "indices": pack(faces.astype("<i2")),
        }
        if kind == "cyclist":
            from .cycle_asset import AXLE, RADIUS, cycle_model

            assets[kind].update(wheels=cycle_model()[3], axle=AXLE, radius=RADIUS)
    return json.dumps(assets, separators=(",", ":")).encode()


def _pose(actor):
    key = actor.get("model") or actor["kind"]
    frames, faces, size = _model(key)
    v = frames[0]
    if len(frames) > 1:
        moving = min(1, np.hypot(actor["vx"], actor["vy"]) / 0.8)
        n = len(frames) - 1
        angle = actor.get("cadence", actor["phase"] * 0.45) if key == "cyclist" else actor["phase"]
        phase = angle / (2 * pi) * n
        t = phase % 1
        i = int(np.floor(phase)) % n
        stride = frames[i + 1] * (1 - t) + frames[1 + (i + 1) % n] * t
        v = v + moving * (stride - v)
    if key == "cyclist":
        from .cycle_asset import roll_wheels

        v = roll_wheels(v, actor["phase"], actor.get("steer", 0.0))
    scale = np.array([actor["length"], actor["width"], actor["height"]]) / size
    c, s = cos(actor["yaw"]), sin(actor["yaw"])
    world = (v * scale) @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) + [
        actor["x"],
        actor["y"],
        actor["z"],
    ]
    color = np.array(list(bytes.fromhex(actor["color"].lstrip("#"))))
    rgb = np.clip(np.rint(faces[:, 4:7] + faces[:, 3:4] * color / 256), 0, 255)
    return world, faces[:, :3], np.column_stack((rgb, faces[:, 7])).astype("u1")


def _intersections(vertices, faces, K, depth, x0, y0, width, height, n, output_depth=None):
    """Ray-cast a tightly bounded camera patch with the drive extra's Embree backend."""
    try:
        from embreex.mesh_construction import TriangleMesh
        from embreex.rtcore_scene import EmbreeScene
    except ImportError as e:
        raise RuntimeError("Install watosim[drive] to render traffic in camera images") from e

    scene = EmbreeScene()
    mesh = TriangleMesh(
        scene, np.ascontiguousarray(vertices, np.float32), np.ascontiguousarray(faces, np.int32)
    )
    inv = np.linalg.inv(K).astype("f")
    step = max(1, 131072 // (width * n))
    hits = np.empty((height * n, width * n), np.int32)
    visible_z = np.full(hits.shape, np.inf, np.float32) if output_depth is not None else None
    u = x0 + (np.arange(width * n, dtype="f") + 0.5) / n
    for start in range(0, height * n, step):
        ids = hits[start : start + step]
        pixels = np.ones((*ids.shape, 3), np.float32)
        pixels[:, :, 0] = u
        pixels[:, :, 1] = y0 + (np.arange(start, start + len(ids), dtype="f")[:, None] + 0.5) / n
        rays = pixels.reshape(-1, 3) @ inv.T
        # Every ray has optical Z = 1. Its hit parameter is measured in metres along Z.
        result = scene.run(np.zeros_like(rays), rays, query="INTERSECT", output=True)
        ids[:] = result["primID"].reshape(ids.shape)
        if depth is not None:
            limit = depth[
                y0 + np.arange(start, start + len(ids))[:, None] // n,
                x0 + np.arange(width * n) // n,
            ]
            ids[(limit > 0) & (result["tfar"].reshape(ids.shape) > limit + 0.015)] = -1
        if visible_z is not None:
            patch = visible_z[start : start + len(ids)]
            np.copyto(patch, result["tfar"].reshape(ids.shape), where=ids >= 0)
    if visible_z is not None:
        # Delay writes until every subpixel has read the unmodified scene depth.
        z = visible_z.reshape(height, n, width, n).min(axis=(1, 3))
        np.copyto(output_depth[y0 : y0 + height, x0 : x0 + width], z, where=np.isfinite(z))
    del mesh
    return hits


def overlay_actors(
    image: np.ndarray, c2w, K, actors, depth=None, signal=None, *, output_depth=None, samples=None
) -> np.ndarray:
    """Render RGB traffic with optional input scene depth and output traffic Z in metres.

    Supply output_depth as a writable copy of the background depth if weather
    will be applied. Traffic hits replace background depth at visible pixels.
    """
    if signal:
        actors = [*(actors or []), *signal_actors(signal)]
    if not actors:
        return image
    height, width = image.shape[:2]
    cam = np.asarray(c2w)
    K = np.asarray(K)
    vertices, faces, colors = [], [], []
    lo, hi = np.array([width, height]), np.zeros(2, int)
    offset = 0
    from .traffic_cars import NAMES, pose

    env = None
    for actor in actors:
        if actor.get("model") in NAMES:
            center = np.array([actor["x"], actor["y"], actor["z"]])
            if (center - cam[:3, 3]) @ cam[:3, 2] < -actor["length"]:
                continue
            if env is None:
                env = np.asarray(Image.fromarray(image).resize((72, 48)))
            foot = (center - cam[:3, 3]) @ cam[:3, :3] @ K.T
            # Local road brightness estimates changes from passing through tree shade.
            light = 1.0
            if (
                foot[2] > 0.0
                and 0.0 < foot[0] < width * foot[2]
                and 0.0 < foot[1] < height * foot[2]
            ):
                u, v = (foot[:2] / foot[2] * [72 / width, 48 / height]).astype(int)
                level = env[max(v - 1, 0) : v + 2, max(u - 1, 0) : u + 2].mean()
                light = 0.73 + 0.27 * np.clip((level - 39) / 102, 0.0, 1.0)
            world, indices, rgba = pose(dict(actor, illumination=light), cam[:3, 3], env)
        else:
            world, indices, rgba = _pose(actor)
        optical = (world - cam[:3, 3]) @ cam[:3, :3]
        if optical[:, 2].max() <= 0.05:
            continue
        p = optical @ K.T
        xy = p[:, :2] / np.maximum(0.05, p[:, 2:])
        a = np.floor(np.clip(xy.min(0), 0, [width, height])).astype(int)
        b = np.ceil(np.clip(xy.max(0), 0, [width, height])).astype(int)
        if np.any(a >= b):
            continue
        lo = np.minimum(lo, a)
        hi = np.maximum(hi, b)
        vertices.append(optical)
        faces.append(indices + offset)
        offset += len(optical)
        colors.append(rgba)
    if not vertices:
        return image
    x0, y0 = lo
    x1, y1 = hi
    w, h = hi - lo
    n = samples if samples is not None else (2 if w * h <= 420000 else 1)
    if type(n) is not int or n not in (1, 2, 3):
        raise ValueError("Expected 1, 2 or 3 samples per axis")
    ids = _intersections(
        np.concatenate(vertices), np.concatenate(faces), K, depth, x0, y0, w, h, n, output_depth
    )
    palette = np.vstack([*colors, np.zeros((1, 4), np.uint8)])
    layer = Image.fromarray(palette[ids]).resize((w, h), Image.Resampling.BOX)
    out = image.copy()
    patch = Image.fromarray(image[y0:y1, x0:x1])
    patch.paste(layer, mask=layer.getchannel("A"))
    out[y0:y1, x0:x1] = np.asarray(patch)
    return out
