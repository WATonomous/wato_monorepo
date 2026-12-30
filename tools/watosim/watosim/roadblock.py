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
"""Perspective-correct, depth-tested construction barrier for RGB cameras."""

from functools import lru_cache

import numpy as np
from PIL import Image, ImageDraw, ImageFilter


@lru_cache(maxsize=1)
def _materials():
    """Paint the moulded casing, reflective panels, retaining bolts and feet once."""
    face = Image.new("RGBA", (960, 400))
    draw = ImageDraw.Draw(face)
    for x in (89, 871):
        draw.rounded_rectangle((x - 100, 342, x + 100, 399), 10, "#242424")
        draw.line((x - 92, 381, x + 92, 381), "#121617", 9)
    draw.rounded_rectangle((0, 0, 959, 358), 13, "#d74b13")
    draw.rounded_rectangle((2, 3, 957, 342), 10, "#f66517", "#ff9e58", 5)
    draw.rounded_rectangle((12, 28, 947, 255), 8, "#af380e")
    panel = Image.new("RGB", (922, 210), "#ff6819")
    stripes = ImageDraw.Draw(panel)
    for x in range(-260, 1060, 202):
        stripes.polygon([(x, 210), (x + 101, 210), (x + 260, 0), (x + 159, 0)], "#f4f4e7")
    face.paste(panel, (19, 35))
    for x in range(54, 900, 130):
        draw.rounded_rectangle((x, 282, x + 72, 317), 10, "#912f0b", "#ff893c", 4)
        draw.line((x + 9, 290, x + 63, 290), "#702408", 6)
    for x in (37, 480, 923):
        for y in (53, 226):
            draw.ellipse((x - 6, y - 6, x + 6, y + 6), "#64605a", "#b8b3a7", 2)
            draw.ellipse((x - 3, y - 3, x + 2, y + 2), "#dfded4")
    side = Image.new("RGBA", (206, 400), "#b13e10")
    draw = ImageDraw.Draw(side)
    draw.rounded_rectangle((20, 50, 185, 285), 15, "#9e360e", "#d2571e", 7)
    draw.rectangle((0, 357, 205, 399), "#181919")
    draw.line((0, 381, 205, 381), "#111314", 9)
    top = Image.new("RGBA", (960, 206), "#ff8839")
    draw = ImageDraw.Draw(top)
    draw.rounded_rectangle((6, 6, 953, 199), 12, "#fc7725", "#ffaf5f", 6)
    for x in (130, 830):
        draw.ellipse((x - 35, 68, x + 35, 138), "#aa3b0b", "#ffb773", 5)
        draw.ellipse((x - 26, 79, x + 26, 127), "#dc5414")
    shade = Image.new("RGBA", (320, 144))
    draw = ImageDraw.Draw(shade)
    draw.rounded_rectangle((22, 22, 298, 122), 14, (0, 0, 0, 108))
    draw.rectangle((35, 62, 285, 111), (0, 0, 0, 176))
    return (
        *map(np.asarray, (face, side, top)),
        np.asarray(shade.filter(ImageFilter.GaussianBlur(9))),
    )


def overlay(rgb: np.ndarray, c2w, K, barrier, depth=None) -> np.ndarray:
    """Project (x, y, ground_z, length, width, height) into a +Z-forward optical camera.

    All dimensions and optical depths are in metres. Zero or NaN depth means no return.
    """
    if barrier is None:
        return rgb
    x, y, z, length, width, height = barrier
    if min(length, width, height) <= 0:
        raise ValueError("Barrier dimensions must be positive")
    h, w = rgb.shape[:2]
    camera = np.asarray(c2w, dtype=float)
    eye = camera[:3, 3]
    proj = np.asarray(K, dtype=float) @ camera[:3, :3].T
    X, Y, Z = np.diag([length, width, height])
    base = np.array([x, y, z])
    face, side, top, shadow = _materials()
    # Each face is a texture origin and two spanning vectors in world space.
    planes = [(shadow, base + 0.84 * Y + 1.6 * X, -1.46 * Y, -2.6 * X)]
    for axis, right, paint in ((X, -Y, face), (Y, X, side)):
        d = (eye - base) @ axis / (axis @ axis)
        if abs(d) > 0.5:
            s = np.sign(d)
            planes.append((paint, base + Z + 0.5 * s * (axis + right), -s * right, -Z))
    if eye[2] > z + height:
        planes.append((top, base + Z + 0.5 * (X + Y), -Y, -X))
    out = rgb.copy()
    for texture, origin, u, v in planes:
        # The third component of the inverse homography is reciprocal depth.
        mat = proj @ np.column_stack([u, v, origin - eye])
        corners = mat @ np.array([[0, 1, 1, 0], [0, 0, 1, 1], [1, 1, 1, 1]])
        if corners[2].max() <= 0.01 or abs(np.linalg.det(mat)) < 1e-10:
            continue
        xy = corners[:2] / np.maximum(0.01, corners[2:])
        x0, y0 = np.floor(np.clip(xy.min(1), 0, [w, h])).astype(int)
        x1, y1 = np.ceil(np.clip(xy.max(1), 0, [w, h])).astype(int)
        if x0 >= x1 or y0 >= y1:
            continue
        a, b, c = np.linalg.inv(mat).astype("f")
        # Supersample small faces only. All work is limited to their image bounds.
        n = 2 if (x1 - x0) * (y1 - y0) < 85000 else 1
        px = x0 + (np.arange((x1 - x0) * n, dtype="f") + 0.5) / n
        py = y0 + (np.arange((y1 - y0) * n, dtype="f")[:, None] + 0.5) / n
        inv = c[0] * px + c[1] * py + c[2]
        t = 1 / np.maximum(inv, 1e-6)
        s = (a[0] * px + a[1] * py + a[2]) * t
        r = (b[0] * px + b[1] * py + b[2]) * t
        mask = (inv > 0) & (inv < 100) & (s >= 0) & (s < 1) & (r >= 0) & (r < 1)
        if depth is not None:
            limit = depth[y0:y1, x0:x1]
            if n > 1:
                limit = limit.repeat(n, 0).repeat(n, 1)
            mask &= (limit <= 0) | np.isnan(limit) | (t <= limit + 0.01)
        th, tw = texture.shape[:2]
        layer = np.zeros((*s.shape, 4), np.uint8)
        layer[mask] = texture[(r[mask] * th).astype(int), (s[mask] * tw).astype(int)]
        if n > 1:
            layer = np.asarray(
                Image.fromarray(layer).resize((x1 - x0, y1 - y0), Image.Resampling.BOX)
            )
        patch = out[y0:y1, x0:x1]
        alpha = layer[:, :, 3:].astype("f") / 255
        patch[:] = patch * (1 - alpha) + layer[:, :, :3] * alpha + 0.5
    return out
