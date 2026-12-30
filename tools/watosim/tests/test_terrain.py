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
"""The contact query, triangle mesh and persisted support must agree."""

import sys

import numpy as np
import pytest

from watosim.terrain import Terrain, fit_terrain, main


def test_barycentric_interpolation_and_normals():
    z = np.array([[0, 2, 0], [1, 5, 1], [0, 0, 1]])
    tile = Terrain([-1, 2], 0.5, z, np.ones_like(z))
    vertices, faces = tile.triangles()
    assert tile.bounds == (-1, 2, 0, 3)
    assert len(faces) == 8
    a, b, c = vertices[faces].transpose(1, 0, 2)
    expected = 0.1 * a + 0.3 * b + 0.6 * c
    x, y, h = expected.T
    np.testing.assert_allclose(tile.height(x, y), h, atol=2e-6)
    n = np.cross(b - a, c - a)
    assert (n[:, 2] > 0).all()
    np.testing.assert_allclose(tile.normal(x, y), n / np.linalg.norm(n, axis=1)[:, None])
    assert tile.height(0, 3) == 1
    assert tile.support(0, 3) == pytest.approx(1 / 8)
    grid = tile.height([[-1], [-0.5], [0]], [2, 2.5, 3])
    np.testing.assert_array_equal(grid, z)
    outside = [np.nan, np.inf, -1.001, 0.01]
    assert np.isnan(tile.height(outside, 2)).all()
    assert np.isnan(tile.normal(outside, 2)).all()
    assert not tile.observed(outside, 2).any()


def test_missing_vertices_remove_only_affected_faces(tmp_path):
    hits = np.array([[8, 12], [7, 0]])
    tile = Terrain([0, 0], 1, [[1, 1], [2, 1]], hits)
    assert tile.observed(0.1, 0.1)
    assert not tile.observed(0.9, 0.9)
    assert np.isnan(tile.height(0.9, 0.9, observed_only=True))
    assert tile.height(0.9, 0.9) == pytest.approx(1.1)
    assert len(tile.triangles()[1]) == 1
    assert len(tile.triangles(include_inferred=True)[1]) == 2
    path = tmp_path / "tile.npz"
    tile.save(path)
    other = Terrain.load(path)
    np.testing.assert_array_equal(tile.hits, other.hits)
    np.testing.assert_array_equal(tile.z, other.z)
    assert other.bounds == tile.bounds


def test_ground_slope_noise_obstacles_holes_and_cliff():
    pytest.importorskip("scipy")
    # Sloped pavement, a 0.5 m step, a missing patch and dense elevated clutter.
    x, y = np.mgrid[0:20:0.125, -8:8:0.125].reshape(2, -1)
    z = 0.04 * x - 0.025 * y + (y >= 5) * 0.5
    z += np.random.default_rng(37).normal(0, 0.015, len(z))
    xyz = np.column_stack((x, y, z))
    visible = (x - 10) ** 2 + y**2 > 1
    clutter = xyz[(x < 8) & (np.abs(y) < 1)] + [0, 0, 1.4]
    cloud = np.vstack([xyz[visible], np.tile(clutter, (6, 1)), [0, np.nan, 0]])
    tile = fit_terrain(cloud, [[0, 0, 0], [0, 0, 0], [20, 0, 0.8]])
    np.testing.assert_allclose(tile.height([4, 6, 10, 12], 0), [0.16, 0.24, 0.4, 0.48], atol=0.02)
    assert tile.height(7.25, 2) == pytest.approx(0.24, abs=0.02)
    assert tile.normal(7.25, 2)[0] == pytest.approx(-0.04, abs=0.02)
    assert tile.observed(6, 0)
    assert not tile.observed(10, 0)
    assert not tile.observed(10, 5)
    assert tile.observed(10, 6)
    vertices, faces = tile.triangles()
    centres = vertices[faces].mean(axis=1)
    assert tile.observed(centres[:, 0], centres[:, 1]).all()
    np.testing.assert_allclose(tile.height(*centres[:, :2].T), centres[:, 2], atol=1e-6)


def test_fit_rejects_missing_evidence():
    pytest.importorskip("scipy")
    with pytest.raises(ValueError, match="No ground"):
        fit_terrain([[1, 0, 10]], [[0, 0, 0], [1, 0, 0]])
    with pytest.raises(ValueError, match="distinct"):
        fit_terrain([[0, 0, 0]], [[1, 0, 0], [1, 0, 0]])
    with pytest.raises(ValueError, match="spacing"):
        fit_terrain([[0, 0, 0]], [[0, 0, 0], [1, 0, 0]], spacing=0)


def test_reality_capture_cli(tmp_path, monkeypatch):
    pytest.importorskip("scipy")
    poses = np.tile(np.eye(4), (2, 1, 1))
    poses[:, 2, 3] = 7
    poses[1, 0, 3] = 5
    x, y = np.mgrid[0:5:0.25, -1:1:0.25].reshape(2, -1)
    cloud = np.column_stack([x, y, np.full_like(x, 7.02)])
    source, output = tmp_path / "lidar.npz", tmp_path / "terrain.npz"
    np.savez(source, points=cloud, poses=poses)
    monkeypatch.setattr(sys, "argv", ["terrain", str(source), str(output)])
    main()
    tile = Terrain.load(output)
    assert tile.observed(2, 0)
    assert tile.height(2, 0) == pytest.approx(7.02, abs=1e-4)


def test_usd_filtered_collider(tmp_path):
    pytest.importorskip("pxr.Usd")
    from pxr import Usd, UsdGeom, UsdPhysics

    tile = Terrain([0, 0], 0.5, [[0, 1], [2, 3]], [[8, 10], [5, 0]])
    path = tmp_path / "ground.usdc"
    tile.export_usd(path)
    stage = Usd.Stage.Open(str(path))
    assert UsdGeom.GetStageUpAxis(stage) == UsdGeom.Tokens.z
    assert UsdGeom.GetStageMetersPerUnit(stage) == 1
    mesh = UsdGeom.Mesh.Get(stage, "/World/Environment/Terrain")
    prim = mesh.GetPrim()
    assert UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get()
    assert UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Get() == "none"
    np.testing.assert_array_equal(mesh.GetFaceVertexCountsAttr().Get(), [3])
    np.testing.assert_array_equal(prim.GetAttribute("primvars:inlierHits").Get(), [8, 10, 5])
    pts = np.asarray(mesh.GetPointsAttr().Get())
    assert pts.shape == (3, 3)
    np.testing.assert_allclose(pts[:, 2], tile.height(pts[:, 0], pts[:, 1]))
