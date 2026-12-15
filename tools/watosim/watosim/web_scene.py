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
"""Prepare immutable WebGL textures once for the local Ring Road viewer."""

from io import BytesIO
from pathlib import Path

import numpy as np
from PIL import Image

from .splats import GaussianCloud
from .terrain import Terrain


def _pack_splats(path: Path) -> tuple[int, bytes]:
    """Three RGBA32F texels per splat, 1024 splats per row, in PLY order."""
    cloud = GaussianCloud.read(path)
    count = len(cloud.means)
    packed = np.zeros(((count + 1023) // 1024 * 1024, 12), dtype="<f4")
    data = packed[:count]
    data[:, :3] = cloud.means
    data[:, 3] = cloud.opacity
    # Upper triangle in xx, xy, xz, yy, yz, zz order.
    data[:, 4:7] = cloud.covariance[:, 0]
    data[:, 7:9] = cloud.covariance[:, 1, 1:]
    data[:, 9] = cloud.covariance[:, 2, 2]
    # Every 24-bit RGB integer is exactly representable in a float32 texel.
    data[:, 10] = np.rint(cloud.rgb) @ np.array([1, 256, 65536], dtype=np.float32)
    del cloud
    return count, packed.tobytes()


def _surface(tile: Path) -> tuple[dict, bytes, bytes]:
    with np.load(tile / "surface.npz", allow_pickle=False) as atlas:
        origin = atlas["origin"]
        res = float(atlas["resolution"].item())
        confidence = Image.fromarray(atlas["confidence"])
    jpeg = tile / "surface.jpg"
    with Image.open(jpeg) as rgb:
        if rgb.size != confidence.size or confidence.mode != "L":
            raise ValueError("Expected an 8-bit confidence map matching the surface image")
        scale = max(1.0, max(rgb.size) / 8192)
        if scale > 1:
            # Keep the texels square and discard only a fractional edge strip.
            size = tuple(max(1, int(d / scale)) for d in rgb.size)
            extent = np.minimum(rgb.size, np.multiply(size, scale))
            box = (0, 0, *extent)
            origin = origin + (extent / size - 1) * res / 2
            encoded = BytesIO()
            rgb.resize(size, Image.Resampling.BICUBIC, box).save(encoded, "JPEG", quality=95)
            image = encoded.getvalue()
            confidence = confidence.resize(size, Image.Resampling.BILINEAR, box)
        else:
            image = jpeg.read_bytes()
    mask = BytesIO()
    confidence.save(mask, "PNG", compress_level=2)
    info = {
        "origin": origin.tolist(),
        "res": res * scale,
        "width": confidence.width,
        "height": confidence.height,
    }
    return info, image, mask.getvalue()


class WebScene:
    """Origins are texel centres. Rows advance along +Y and columns along +X."""

    def __init__(self, tile: Path):
        count, scene = _pack_splats(tile / "scene.ply")
        surface, jpeg, confidence = _surface(tile)
        ground = Terrain.load(tile / "terrain.npz")
        width, height = ground.z.shape
        terrain = {
            "origin": ground.origin.tolist(),
            "res": ground.spacing,
            "width": width,
            "height": height,
        }
        self.meta = {"count": count, "surface": surface, "terrain": terrain}
        self._assets = {
            "/scene": scene,
            "/surface.jpg": jpeg,
            "/confidence": confidence,  # PNG, 0 = no coverage, 255 = full atlas weight.
            "/terrain": ground.z.T.astype("<f4", copy=False).tobytes(),
            "/shadow.png": (tile / "chase" / "shadow.png").read_bytes(),
            "/eve.png": (tile / "chase" / "eve.png").read_bytes(),
        }

    def get(self, path: str) -> bytes | None:
        """Return the precomputed bytes for a known route, or None for a missing route."""
        return self._assets.get(path)
