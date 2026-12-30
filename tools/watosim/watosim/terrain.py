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
"""Estimate a local, Z-up road surface from registered LiDAR and a ground path.

The interpolant and the USD mesh use the same diagonal in every grid cell.
Support measures sample density only. Use observed() before treating an
interpolated result as a supported contact.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path

import numpy as np


@dataclass
class Terrain:
    """Rectangular terrain in metres, with X on axis 0 and Y on axis 1."""

    origin: np.ndarray
    spacing: float
    z: np.ndarray
    hits: np.ndarray

    def __post_init__(self):
        self.origin = np.asarray(self.origin, dtype=float)
        self.z = np.asarray(self.z, dtype=np.float32)
        self.hits = np.asarray(self.hits)
        if (
            self.origin.shape != (2,)
            or not np.isfinite(self.origin).all()
            or not np.isfinite(self.spacing)
            or self.spacing <= 0
            or self.z.ndim != 2
            or min(self.z.shape) < 2
            or self.z.shape != self.hits.shape
            or not np.isfinite(self.z).all()
            or not np.issubdtype(self.hits.dtype, np.integer)
            or (self.hits < 0).any()
        ):
            raise ValueError("Expected a finite height grid and matching nonnegative hit counts")

    @property
    def bounds(self):
        """Return xmin, ymin, xmax, ymax, inclusive."""
        return (*self.origin, *(self.origin + self.spacing * (np.array(self.z.shape) - 1)))

    def _query(self, x, y):
        x, y = np.broadcast_arrays(np.asarray(x, dtype=float), np.asarray(y, dtype=float))
        lo, bottom, hi, top = self.bounds
        valid = (x >= lo) & (x <= hi) & (y >= bottom) & (y <= top)
        a = (np.where(valid, x, lo) - lo) / self.spacing
        b = (np.where(valid, y, bottom) - bottom) / self.spacing
        i = np.minimum(a.astype(np.intp), self.z.shape[0] - 2)
        j = np.minimum(b.astype(np.intp), self.z.shape[1] - 2)
        u, v = a - i, b - j
        lower = u + v <= 1
        # Both triangles share the (1, 0) -> (0, 1) edge.
        corner = (~lower).astype(np.intp)
        return valid, i, j, corner, u, v

    def height(self, x, y, *, observed_only=False):
        """Interpolate the triangulated height. Outside the rectangle returns NaN."""
        valid, i, j, k, u, v = self._query(x, y)
        upper = np.maximum(u + v - 1, 0)
        z = (
            np.abs(1 - u - v) * self.z[i + k, j + k]
            + (u - upper) * self.z[i + 1, j]
            + (v - upper) * self.z[i, j + 1]
        )
        if observed_only:
            valid &= self.observed(x, y)
        return np.where(valid, z, np.nan)

    def normal(self, x, y):
        """Return the upward unit normal of the containing triangle."""
        valid, i, j, k, _, _ = self._query(x, y)
        dzdx = (self.z[i + 1, j + k] - self.z[i, j + k]) / self.spacing
        dzdy = (self.z[i + k, j + 1] - self.z[i + k, j]) / self.spacing
        n = np.stack((-dzdx, -dzdy, np.ones_like(dzdx)), axis=-1)
        n /= np.linalg.norm(n, axis=-1, keepdims=True)
        return np.where(valid[..., None], n, np.nan)

    def support(self, x, y):
        """Weakest vertex's sample count, saturating at eight nearby returns."""
        valid, i, j, k, _, _ = self._query(x, y)
        count = np.minimum(
            self.hits[i + k, j + k], np.minimum(self.hits[i + 1, j], self.hits[i, j + 1])
        )
        return np.where(valid, np.minimum(count / 8, 1.0), 0.0)

    def observed(self, x, y):
        """All three vertices have direct inlier measurements."""
        return self.support(x, y) > 0

    def triangles(self, include_inferred=False):
        """Return XYZ vertices and counterclockwise triangle indices."""
        nx, ny = self.z.shape
        a, b = np.indices((nx, ny), dtype=np.float32)
        xy = self.origin + self.spacing * np.column_stack((a.ravel(), b.ravel()))
        vertices = np.column_stack((xy, self.z.ravel())).astype(np.float32)
        start = np.arange(nx * ny, dtype=np.int32).reshape(nx, ny)[:-1, :-1].reshape(-1, 1)
        offsets = np.array([0, ny, 1, 1, ny, ny + 1], dtype=np.int32)
        faces = (start + offsets).reshape(-1, 3)
        if not include_inferred:
            faces = faces[(self.hits.ravel()[faces] > 0).all(axis=1)]
        return vertices, faces

    def save(self, path):
        """Persist heights and the post-filtering evidence grid without pickle."""
        with Path(path).open("wb") as stream:
            np.savez_compressed(
                stream,
                version=1,
                origin=self.origin,
                spacing=self.spacing,
                z=self.z,
                hits=self.hits,
            )

    @classmethod
    def load(cls, path):
        with np.load(path, allow_pickle=False) as data:
            if data["version"].item() != 1:
                raise ValueError("Unsupported terrain format")
            return cls(data["origin"], float(data["spacing"].item()), data["z"], data["hits"])

    def export_usd(self, path, include_inferred=False):
        """Write a static triangle collider. Unsupported triangles default to holes."""
        from pxr import Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

        from .usd_scene import _material

        vertices, faces = self.triangles(include_inferred)
        if not len(faces):
            raise ValueError("No supported triangles for export")
        # Remove unused nodes so the default extent also reflects measured coverage.
        used, remap = np.unique(faces.ravel(), return_inverse=True)
        pts = vertices[used]
        stage = Usd.Stage.CreateNew(str(Path(path).resolve()))
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
        mesh = UsdGeom.Mesh.Define(stage, "/World/Environment/Terrain")
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(pts))
        mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(remap.astype(np.int32)))
        mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(faces), 3, np.int32)))
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        mesh.CreateExtentAttr(Vt.Vec3fArray.FromNumpy(np.stack([pts.min(0), pts.max(0)])))
        prim = mesh.GetPrim()
        hits = UsdGeom.PrimvarsAPI(prim).CreatePrimvar(
            "inlierHits", Sdf.ValueTypeNames.IntArray, UsdGeom.Tokens.vertex
        )
        hits.Set(Vt.IntArray.FromNumpy(self.hits.ravel()[used].astype(np.int32)))
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(_material(stage, "Asphalt"))
        UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr(True)
        UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr("none")
        stage.GetRootLayer().Save()


def fit_terrain(points, path, *, spacing=0.25, margin=12.0):
    """Fit a single-valued ground layer near the recorded XY path.

    Both arrays use the same metric frame. Path Z must be the vehicle ground
    reference, not a roof sensor. Use a separate tile for every crossing level.
    """
    from scipy.ndimage import gaussian_filter, gaussian_filter1d
    from scipy.spatial import cKDTree

    points = np.asarray(points)
    path = np.asarray(path, dtype=float)
    if (
        points.ndim != 2
        or points.shape[1] < 3
        or path.ndim != 2
        or path.shape[1] != 3
        or len(path) < 2
        or not np.isfinite(path).all()
    ):
        raise ValueError("Expected XYZ points and two or more finite XYZ path samples")
    if not np.isfinite([spacing, margin]).all() or spacing <= 0 or margin < spacing:
        raise ValueError("Expected finite margin >= spacing > 0")
    origin = np.floor((path[:, :2].min(0) - margin) / spacing) * spacing
    size = np.ceil((path[:, :2].max(0) + margin - origin) / spacing) + 1
    if size.prod() > 4_000_000:
        raise ValueError("Split the drive into smaller tiles or increase grid spacing")
    shape = tuple(size.astype(int))
    arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1))]
    if not arc[-1] > 0:
        raise ValueError("At least two distinct XY path samples required")
    unique = np.r_[True, np.diff(arc) > 0]
    # Dense path lookup keeps the elevation prior stable across sample gaps.
    s = np.linspace(0, arc[-1], int(np.ceil(arc[-1] / spacing)) + 1)
    track = np.stack([np.interp(s, arc[unique], v[unique]) for v in path.T], axis=1)
    xy = origin + spacing * np.indices(shape).reshape(2, -1).T
    lateral, nearest = cKDTree(track[:, :2]).query(xy)
    prior = gaussian_filter1d(track[:, 2], 1.0 / spacing, mode="nearest")[nearest]

    # Reject returns too far above or below the path. Permit greater crossfall
    # off the centreline, bounded to exclude most facades and vegetation.
    p = points[:, :3]
    good = np.isfinite(p).all(axis=1)
    for axis in (0, 1):
        good &= (p[:, axis] >= origin[axis]) & (p[:, axis] <= origin[axis] + size[axis] * spacing)
    p = p[good]
    ix = np.rint((p[:, :2] - origin) / spacing).astype(np.intp)
    good = (ix < size).all(axis=1)
    ids = ix[good, 0] * shape[1] + ix[good, 1]
    delta = p[good, 2] - prior[ids]
    envelope = np.minimum(1.05, 0.36 + 0.105 * lateral[ids])
    keep = (lateral[ids] <= margin) & (np.abs(delta) <= envelope)
    ids, delta = ids[keep], delta[keep]
    if len(ids) == 0:
        raise ValueError("No ground candidates near the path")

    # One median per grid point keeps densely scanned objects from dominating.
    order = np.lexsort((delta, ids))
    bins, start, counts = np.unique(ids[order], return_index=True, return_counts=True)
    medians = np.zeros(len(xy))
    medians[bins] = (
        delta[order[start + (counts - 1) // 2]] + delta[order[start + counts // 2]]
    ) / 2

    def smooth(field, weights, radius):
        sigma = radius / spacing
        denominator = gaussian_filter(weights.reshape(shape), sigma)
        numerator = gaussian_filter((field * weights).reshape(shape), sigma)
        return (numerator / np.maximum(denominator, 1e-8)).ravel(), denominator.ravel()

    local, _ = smooth(medians, np.bincount(ids, minlength=len(xy)).clip(0, 8).astype(float), 0.7)
    inlier = (np.abs(delta - local[ids]) <= 0.24) & (np.abs(delta - medians[ids]) <= 0.24)
    hits = np.bincount(ids[inlier], minlength=len(xy))
    # Do not bridge sudden elevation jumps with collision triangles. A small
    # stencil suppresses range noise before comparing neighbouring samples.
    edge_z, _ = smooth(medians, np.minimum(hits / 8, 1.0), 0.45 * spacing)
    edges = np.zeros(shape, dtype=bool)
    for axis in (0, 1):
        z = np.swapaxes((prior + edge_z).reshape(shape), 0, axis)
        seen = np.swapaxes(hits.reshape(shape), 0, axis) > 0
        jumps = (np.abs(np.diff(z, axis=0)) > max(0.28, 0.70 * spacing)) & seen[1:] & seen[:-1]
        nodes = np.swapaxes(edges, 0, axis)
        nodes[1:] |= jumps
        nodes[:-1] |= jumps
    hits[edges.ravel()] = 0
    if not hits.any():
        raise ValueError("No consistent ground samples")
    weights = np.minimum(hits / 8, 1.0)
    # Fade smoothly into a broader estimate in gaps, and into the odometry
    # prior where even the broad footprint has insufficient support.
    fine, density = smooth(medians, weights, 0.42)
    broad, context = smooth(medians, weights, 1.5)
    blend = np.clip(density / 0.12, 0, 1)
    offset = fine * blend + broad * np.clip(context / 0.05, 0, 1) * (1 - blend)
    return Terrain(origin, spacing, (prior + offset).reshape(shape), hits.reshape(shape))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="LiDAR NPZ from watosim.reality_data")
    parser.add_argument("output", type=Path, help="Fitted terrain NPZ")
    parser.add_argument("--usd", type=Path)
    parser.add_argument("--spacing", type=float, default=0.25)
    parser.add_argument("--margin", type=float, default=12.0)
    args = parser.parse_args()
    with np.load(args.source, allow_pickle=False) as data:
        if "poses" in data:
            track = data["poses"][:, :3, 3]
        else:
            track = data["path"] if "path" in data else data["vehicle"]
        tile = fit_terrain(data["points"], track, spacing=args.spacing, margin=args.margin)
    tile.save(args.output)
    if args.usd:
        tile.export_usd(args.usd)
    print(f"{tile.hits.sum()} accepted returns, {np.count_nonzero(tile.hits)} supported nodes")


if __name__ == "__main__":
    main()
