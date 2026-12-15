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
"""Measured terrain, first-return occlusion and contact regressions."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from watosim.sensing import rotation
from watosim.terrain import Terrain
from watosim.tile_lidar import HEIGHT, TileLidar, _curb_segments, _range_errors, _stable_cells
from watosim.types import Pose


def _tile(path, cells=(), curbs=(), grade=0.0, hole=False):
    pytest.importorskip("embreex")
    x = np.arange(-20.0, 21.0)
    z = grade * np.broadcast_to(x[:, None], (41, 41))
    hits = np.ones(z.shape, dtype=np.int32)
    if hole:
        hits[21:, :] = 0
    Terrain([-20.0, -20.0], 1.0, z, hits).save(path / "terrain.npz")
    np.savez(
        path / "obstacles.npz",
        version=1,
        cells=np.array(cells).reshape(-1, 3),
        edge=0.2,
        curbs=np.array(curbs).reshape(-1, 2, 4),
    )
    return path


def test_count_distinct_scan_visits():
    terr = Terrain([-2, -2], 1.0, np.zeros((5, 5)), np.ones((5, 5), np.int32))
    points = np.repeat(
        [[0.05, 0.05, 0.8], [0.05, 0.05, 0.0], [-0.13, 0.05, 1.0], [-0.13, 1.1, 1.0]], 4, axis=0
    )
    # Same-scan multiplicity, ground returns and short tracks do not supply support.
    stamps = np.array([0, 0, 0, 15, 0, 6, 12, 18, 4, 1, 7, 1, 0, 1, 2, 3])
    cells, count = _stable_cells(points, stamps, terr, 0.20)
    assert cells.tolist() == [[-1, 0, 5]]
    assert count.tolist() == [3]
    assert not len(_stable_cells(points, stamps, terr, 0.1, min_scans=5)[0])
    assert _stable_cells(points[:0], stamps[:0], terr, 0.20)[0].shape == (0, 3)
    with pytest.raises(ValueError):
        _stable_cells(points, stamps[1:], terr, 0.20)


def test_raw_curb_estimate_keeps_driveway_open():
    floor = Terrain([0, -5], 0.5, np.zeros((23, 21)), np.ones((23, 21), np.int32))
    xy = np.stack(
        np.meshgrid(np.arange(0.25, 10, 0.5), np.arange(-4.0, 4.0, 0.125)), axis=2
    ).reshape(-1, 2)
    z = 0.14 * ((xy[:, 1] < -2.0) & ((xy[:, 0] < 3.0) | (xy[:, 0] > 7.0)))
    pts = np.repeat(np.column_stack((xy, z)), 5, axis=0)
    edges = _curb_segments(pts, np.array([[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]]), floor)
    assert len(edges) > 5
    assert np.all(np.abs(edges[:, :, 1] + 2.0) < 0.15)
    assert not np.any((edges[:, :, 0] > 3.0) & (edges[:, :, 0] < 7.0))


def test_terrain_ray_and_gap(tmp_path):
    lidar = TileLidar(_tile(tmp_path, grade=0.04, hole=True))
    pose = Pose(0.0, 0.0, 0.0)
    scan = lidar.capture(pose, 97)
    assert scan.time_ns == 97 and scan.points.shape[1] == 4
    p = scan.points
    assert len(p) > 100
    np.testing.assert_allclose(p[:, 2], p[:, 0] * 0.04, atol=1.0e-5)
    np.testing.assert_allclose(lidar.above_ground(pose, scan), 0.0, atol=1e-5)
    assert np.all(p[:, 0] <= 1.0e-5)  # No returns from terrain with no scan support.
    assert np.all((p[:, 3] > 0) & (p[:, 3] < 1))
    with pytest.raises(ValueError):
        lidar.capture(Pose(100.0, 0.0, 0.0), 0)


def test_no_supported_surface(tmp_path):
    tile = _tile(tmp_path)
    terrain = Terrain.load(tile / "terrain.npz")
    terrain.hits[:] = 0
    terrain.save(tile / "terrain.npz")
    lidar = TileLidar(tile)
    pose = Pose(0.0, 0.0, 0.0)
    scan = lidar.capture(pose, 123)
    assert scan.points.shape == (0, 4)
    assert lidar.above_ground(pose, scan).shape == (0,)


def test_barrier_first_surface_and_heading(tmp_path):
    tile = _tile(tmp_path, cells=[[40, 0, 10]])
    direct = TileLidar(tile)
    blocked = TileLidar(tile, (5.0, 0.0, 0.0, 1.0, 2.0, 3.0))
    rays = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], np.float32)
    direct.rays = blocked.rays = rays
    pose = Pose(0.0, 0.1, 0.0)
    np.testing.assert_allclose(
        direct.capture(pose, 0).points[:, :3], [[8.0, 0.0, HEIGHT]], atol=1e-5
    )
    np.testing.assert_allclose(
        blocked.capture(pose, 0).points[:, :3], [[4.5, 0.0, HEIGHT]], atol=1e-5
    )
    np.testing.assert_allclose(
        blocked.capture(Pose(0.0, 0.1, -np.pi / 2), 10).points[:, :3],
        [[0.0, 4.5, HEIGHT]],
        atol=1e-5,
    )
    assert blocked.contacts(pose) == ()
    assert blocked.contacts(Pose(2.5, 0.0, 0.0)) == ("barrier",)
    assert blocked.contacts(Pose(2.5, 0.0, np.pi / 2)) == ()
    assert blocked.contacts(Pose(7.7, 0.0, 0.0)) == ("obstacle",)
    with pytest.raises(ValueError):
        TileLidar(tile, barrier=(1, 2, 3, 4, -5, 6))


def test_range_check_counts_misses_and_occluded_returns(tmp_path):
    lidar = TileLidar(_tile(tmp_path), (8.0, 0.0, 0.0, 2.0, 2.0, 3.0))
    path = np.array([[-15.0, 0, 0], [0, 0, 0], [15, 0, 0]])
    samples = np.array([[-8, 0, 0], [7, 0, 1], [10, 0, 1], [-9, 0, HEIGHT]], np.float32)
    result = _range_errors(lidar, samples, np.ones(4, np.int32), path)
    assert result["ground"]["within_half_m"] == 1
    assert result["elevated"]["rays"] == 3
    assert result["elevated"]["hits"] == 2
    assert result["elevated"]["within_half_m"] == 1


def test_wheel_curb_and_overhead_exclusion(tmp_path):
    curb = [[[1.0, -0.8, 0.0, 0.14], [1.5, -0.8, 0.0, 0.14]]]
    lidar = TileLidar(_tile(tmp_path, cells=[[0, 0, 16]], curbs=curb))
    assert lidar.contacts(Pose(0, 0, 0)) == ("curb",)
    assert lidar.contacts(Pose(0, 0.5, 0)) == ()
    assert lidar.contacts(Pose(0, 0, np.pi / 2)) == ()
    # A beam aimed down at the centre of the curb meets the face ahead of the floor.
    direction = np.array([[1.25, -0.8, 0.07 - HEIGHT]], np.float32)
    lidar.rays = direction / np.linalg.norm(direction)
    np.testing.assert_allclose(
        lidar.capture(Pose(0, 0, 0), 0).points[:, :3], [[1.25, -0.8, 0.07]], atol=1.0e-5
    )


def test_ring_road_path_and_turnout():
    pytest.importorskip("embreex")
    tile = Path(__file__).resolve().parents[1] / "ring-road"
    if not (tile / "obstacles.npz").is_file():
        pytest.skip("Bundled Ring Road capture required")
    lidar = TileLidar(tile)
    path = np.load(tile / "path.npz")["points"]
    x, y = path[:, :2].T
    yaw = np.arctan2(np.gradient(y), np.gradient(x))
    poses = [Pose(xx, yy, heading) for xx, yy, heading in zip(x, y, yaw, strict=True)]

    def offset(p, lateral):
        dx, dy = rotation(p.yaw) @ [0.0, lateral]
        return Pose(p.x + dx, p.y + dy, p.yaw)

    for displacement in (0.0, 1.0, -1.0):
        assert all(not lidar.contacts(offset(pose, displacement)) for pose in poses)

    # The lowered curb at the access road creates an actual break.
    assert "curb" in lidar.contacts(offset(poses[np.argmin(abs(x - 37.0))], -1.95))
    assert not lidar.contacts(offset(poses[np.argmin(abs(x - 60.0))], -1.95))
    assert "obstacle" in lidar.contacts(offset(poses[np.argmin(abs(x - 108.0))], -3.5))
    a = lidar.capture(poses[100], 0).points
    b = lidar.capture(poses[100], 1).points
    assert len(a) > 10000
    np.testing.assert_array_equal(a, b)
    assert not np.array_equal(a, lidar.capture(offset(poses[100], 1.0), 2).points)
