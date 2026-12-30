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
"""Static Gaussian backgrounds. Only describes appearance, never physics."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path

import numpy as np

SH_DC = 1 / np.sqrt(4 * np.pi)
_TYPES = {
    "float": "f4",
    "float32": "f4",
    "double": "f8",
    "float64": "f8",
    "char": "i1",
    "int8": "i1",
    "uchar": "u1",
    "uint8": "u1",
    "short": "i2",
    "int16": "i2",
    "ushort": "u2",
    "uint16": "u2",
    "int": "i4",
    "int32": "i4",
    "uint": "u4",
    "uint32": "u4",
}
_FIELDS = (
    "x",
    "y",
    "z",
    "f_dc_0",
    "f_dc_1",
    "f_dc_2",
    "opacity",
    "scale_0",
    "scale_1",
    "scale_2",
    "rot_0",
    "rot_1",
    "rot_2",
    "rot_3",
)


def _read_vertices(path: str | Path) -> np.ndarray:
    """Read the first PLY vertex element. Unused SH fields stay on disk for binary PLY."""
    with open(path, "rb") as handle:
        if handle.readline(16).strip() != b"ply":
            raise ValueError("Expected a PLY file")
        encoding = None
        fields = []
        count = None
        in_vertex = False
        while True:
            line = handle.readline(8192)
            if not line or handle.tell() > 1_048_576:
                raise ValueError("Incomplete or oversized PLY header")
            tokens = line.decode("ascii").strip().split()
            if not tokens or tokens[0] in {"comment", "obj_info"}:
                continue
            if tokens[0] == "end_header":
                break
            if tokens[0] == "format" and len(tokens) == 3:
                encoding = tokens[1]
            elif tokens[0] == "element" and len(tokens) == 3:
                in_vertex = tokens[1] == "vertex"
                if in_vertex:
                    count = int(tokens[2])
                elif count is None and int(tokens[2]) != 0:
                    raise ValueError("PLY must store vertices before other elements")
            elif tokens[0] == "property" and in_vertex:
                if len(tokens) != 3 or tokens[1] not in _TYPES:
                    raise ValueError("PLY vertex properties must be numeric scalars")
                fields.append((tokens[2], _TYPES[tokens[1]]))
        if count is None or count <= 0:
            raise ValueError("Expected at least one PLY vertex")
        missing = set(_FIELDS).difference(name for name, _ in fields)
        if missing:
            raise ValueError("Missing 3DGS fields: " + ", ".join(sorted(missing)))
        dtype = np.dtype(fields)
        if encoding == "ascii":
            vertices = np.loadtxt(handle, dtype=dtype, max_rows=count, ndmin=1)
            if len(vertices) != count:
                raise ValueError("Truncated PLY vertex data")
            return vertices
        endian = {"binary_little_endian": "<", "binary_big_endian": ">"}.get(encoding)
        if not endian:
            raise ValueError(f"Unsupported PLY format {encoding!r}")
        return np.memmap(
            handle, mode="r", dtype=dtype.newbyteorder(endian), offset=handle.tell(), shape=(count,)
        )


def _rotations(quats: np.ndarray) -> np.ndarray:
    norms = np.linalg.norm(quats, axis=1, keepdims=True)
    if np.any(norms < 1e-12):
        raise ValueError("Zero rotation quaternion in PLY")
    w, x, y, z = (quats / norms).T
    return np.stack(
        (
            1 - 2 * (y * y + z * z),
            2 * (x * y - z * w),
            2 * (x * z + y * w),
            2 * (x * y + z * w),
            1 - 2 * (x * x + z * z),
            2 * (y * z - x * w),
            2 * (x * z - y * w),
            2 * (y * z + x * w),
            1 - 2 * (x * x + y * y),
        ),
        axis=1,
    ).reshape(-1, 3, 3)


@dataclass(frozen=True, slots=True)
class GaussianCloud:
    means: np.ndarray  # N x 3 in map metres
    covariance: np.ndarray  # N x 3 x 3 in map metres squared
    rgb: np.ndarray  # N x 3 in [0, 255]
    opacity: np.ndarray  # N in [0, 1]

    @classmethod
    def read(cls, path: str | Path, world_from_ply=None) -> GaussianCloud:
        """Load standard uncompressed 3DGS PLY and optionally register it to the map."""
        transform = np.asarray(
            np.eye(4) if world_from_ply is None else world_from_ply, dtype=np.float64
        )
        if (
            transform.shape != (4, 4)
            or not np.isfinite(transform).all()
            or not np.allclose(transform[3], (0, 0, 0, 1))
            or abs(np.linalg.det(transform[:3, :3])) < 1e-20
        ):
            raise ValueError("world_from_ply must be a nonsingular affine 4x4 matrix")
        vertices = _read_vertices(path)
        xyz = np.empty((len(vertices), 3), dtype=np.float64)
        cov = np.empty((len(vertices), 3, 3), dtype=np.float32)
        rgb = np.empty((len(vertices), 3), dtype=np.float32)
        opacity = np.empty(len(vertices), dtype=np.float32)
        # Decode in blocks so a full set of view-dependent SH coefficients is never copied.
        for start in range(0, len(vertices), 65536):
            sl = slice(start, start + 65536)
            v = np.stack([vertices[name][sl] for name in _FIELDS], axis=1).astype(float)
            if not np.isfinite(v).all():
                raise ValueError("Non-finite 3DGS parameters")
            xyz[sl] = v[:, :3] @ transform[:3, :3].T + transform[:3, 3]
            rgb[sl] = 255 * np.clip(0.5 + SH_DC * v[:, 3:6], 0, 1)
            opacity[sl] = 1 / (1 + np.exp(-np.clip(v[:, 6], -50, 50)))
            scales = np.exp(np.clip(v[:, 7:10], -20, 15))
            basis = transform[:3, :3] @ (_rotations(v[:, 10:14]) * scales[:, None, :])
            cov[sl] = basis @ basis.transpose(0, 2, 1)
        return cls(xyz, cov, rgb, opacity)

    def composite(
        self,
        image: np.ndarray,
        depth: np.ndarray,
        origin: np.ndarray,
        camera_from_world: np.ndarray,
        focal: float,
        near: float,
    ) -> None:
        """Composite in-place over opaque RGB geometry using its optical-axis depth."""
        h, w = depth.shape
        centers = (self.means - origin) @ camera_from_world.T
        # A first-order projection is invalid for off-axis centers near the eye.
        # Cull outside an expanded frustum before constructing any Jacobians.
        cone = centers[:, 2] * (0.675 / focal)
        idx = np.flatnonzero(
            (centers[:, 2] > near)
            & (np.abs(centers[:, 0]) <= w * cone)
            & (np.abs(centers[:, 1]) <= h * cone)
            & (self.opacity >= 1 / 255)
        )
        if not len(idx):
            return
        # Push each covariance through the perspective projection Jacobian.
        xyz = centers[idx]
        z = xyz[:, 2]
        uv = xyz[:, :2] / z[:, None]
        jac = camera_from_world[:2] - uv[:, :, None] * camera_from_world[2]
        jac *= (focal / z)[:, None, None]
        sigma = jac @ self.covariance[idx] @ jac.transpose(0, 2, 1)
        a, b, c = sigma[:, 0, 0] + 0.30, sigma[:, 0, 1], sigma[:, 1, 1] + 0.30
        u, v = (uv * focal + ((w - 1) / 2, (h - 1) / 2)).T
        rx, ry = 3 * np.sqrt(a), 3 * np.sqrt(c)
        visible = np.flatnonzero((u + rx >= 0) & (v + ry >= 0) & (u - rx < w) & (v - ry < h))
        if len(visible) >= 128:
            # Group contributions by pixel for dense scenes. For a handful of large
            # ellipses, contiguous rectangular slices below are cheaper.
            ordered = visible[np.argsort(-z[visible], kind="stable")]
            x0 = np.clip(np.ceil(u - rx), 0, w).astype(int)
            x1 = np.clip(np.floor(u + rx) + 1, 0, w).astype(int)
            y0 = np.clip(np.ceil(v - ry), 0, h).astype(int)
            y1 = np.clip(np.floor(v + ry) + 1, 0, h).astype(int)
            widths = x1 - x0
            counts = ((y1 - y0) * widths)[ordered]
            ends = np.cumsum(counts)
            starts = ends - counts
            # Bound the temporary footprint even for clouds with many broad ellipses.
            for start in range(0, int(ends[-1]), 131072):
                pixel = np.arange(start, min(start + 131072, ends[-1]))
                owners = np.searchsorted(ends, pixel, side="right")
                j = ordered[owners]
                row, col = np.divmod(pixel - starts[owners], widths[j])
                x, y = x0[j] + col, y0[j] + row
                dx, dy = x - u[j], y - v[j]
                aa, bb, cc = a[j], b[j], c[j]
                d2 = ((cc * dx - 2 * bb * dy) * dx + aa * dy * dy) / (aa * cc - bb * bb)
                keep = (d2 <= 9) & (z[j] < depth[y, x])
                if not keep.any():
                    continue
                ids = idx[j[keep]]
                alpha = self.opacity[ids] * np.exp(-0.5 * d2[keep])
                _blend_pixels(image, y[keep] * w + x[keep], self.rgb[ids], alpha)
            return
        xs = np.arange(w, dtype=np.float32)
        ys = np.arange(h, dtype=np.float32)
        for j in visible[np.argsort(-z[visible], kind="stable")]:
            x0, x1 = max(0, int(u[j] - rx[j])), min(w, int(u[j] + rx[j]) + 1)
            y0, y1 = max(0, int(v[j] - ry[j])), min(h, int(v[j] + ry[j]) + 1)
            dx = xs[None, x0:x1] - u[j]
            dy = ys[y0:y1, None] - v[j]
            d2 = ((c[j] * dx - 2 * b[j] * dy) * dx + a[j] * dy * dy) / (a[j] * c[j] - b[j] * b[j])
            visible_pixel = (d2 <= 9) & (z[j] < depth[y0:y1, x0:x1])
            alpha = (visible_pixel * self.opacity[idx[j]] * np.exp(-0.5 * d2))[..., None]
            tile = image[y0:y1, x0:x1]
            tile[:] = tile + (self.rgb[idx[j]] - tile) * alpha


def _blend_pixels(image, pixels, rgb, alpha):
    """Blend one batch of far-to-near samples, sorting by pixel within the batch."""
    order = np.argsort(pixels, kind="stable")
    keys = pixels[order]
    starts = np.r_[0, np.flatnonzero(keys[1:] != keys[:-1]) + 1]
    ends = np.r_[starts[1:], len(keys)]
    # Each sample is attenuated by all closer samples in its pixel. Sum in
    # log space to avoid underflow when many translucent layers coincide.
    alpha = np.minimum(alpha[order], 1.0 - 1e-10)
    prefix = np.r_[0.0, np.cumsum(np.log1p(-alpha))]
    weight = alpha * np.exp(np.repeat(prefix[ends], ends - starts) - prefix[1:])
    background = np.exp(prefix[ends] - prefix[starts])
    colors = np.add.reduceat(rgb[order] * weight[:, None], starts, axis=0)
    dest = np.divmod(keys[starts], image.shape[1])
    image[dest] = np.clip(colors + image[dest] * background[:, None], 0, 255)


def write_demo_ply(path: str | Path) -> None:
    """Generate a small untrained pair of roadside tree rows for a +x straight road."""
    rows = []
    for side in (-1, 1):
        for x in (9, 15, 21, 28, 36):
            y = side * 4.3
            parts = [
                ((x, y, 1.25), (0.16, 0.15, 0.95), (88, 64, 37), 0),
                ((x, y, 3.3), (0.85, 0.88, 1.05), (29, 93, 50), 0),
                ((x - 0.3, y + 0.45, 3.9), (0.58, 0.72, 0.85), (56, 126, 63), 0.62),
                ((x - 0.3, y - 0.55, 3.3), (0.52, 0.58, 0.68), (42, 106, 54), -0.53),
                ((x - 0.35, y, 4.55), (0.52, 0.58, 0.65), (90, 148, 71), 0),
            ]
            for pos, scales, color, angle in parts:
                dc = (np.asarray(color) / 255 - 0.5) / SH_DC
                rotation = (np.cos(angle / 2), np.sin(angle / 2), 0.0, 0.0)
                rows.append((*pos, *dc, 5.0, *np.log(scales), *rotation))
    with open(path, "w", encoding="ascii") as out:
        out.write(f"ply\nformat ascii 1.0\nelement vertex {len(rows)}\n")
        out.writelines(f"property float {field}\n" for field in _FIELDS)
        out.write("end_header\n")
        np.savetxt(out, rows, fmt="%.9g")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=write_demo_ply.__doc__)
    parser.add_argument("path", type=Path)
    write_demo_ply(parser.parse_args().path)
