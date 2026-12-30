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
"""Checks for EVE lane orientation and short-baseline georeferencing."""

import numpy as np
import pytest

from watosim.route import Route
from watosim.terrain import Terrain
from watosim.tile_map import TileMap, _lane, _register, _rotation


def test_projected_xy_round_trip_and_gps_domain(demo_tile):
    m = TileMap(demo_tile)
    e, n = m.to_utm(*m.route.T)
    x, y = m.from_utm(e, n)
    np.testing.assert_allclose(np.column_stack([x, y]), m.route, rtol=0, atol=1e-8)
    for point in ((500, 0, 0), (0, float("nan"), 0), (0, 0, float("inf"))):
        with pytest.raises(ValueError, match="domain"):
            m.gps(*point)


def test_local_inverse_projection_vs_proj(demo_tile):
    pyproj = pytest.importorskip("pyproj")
    m = TileMap(demo_tile)
    converter = pyproj.Transformer.from_crs(32617, 4326, always_xy=True)
    lon, lat = converter.transform(*m.to_utm(*m.route.T))
    out_lat, out_lon, z = m.gps(*m.route.T, 0.0)
    np.testing.assert_allclose(out_lat, lat, rtol=0, atol=1e-10)
    np.testing.assert_allclose(out_lon, lon, rtol=0, atol=1e-10)
    np.testing.assert_allclose(z, m.origin[2])


def test_generated_lane_geometry_and_terrain_support(demo_tile):
    m = TileMap(demo_tile)
    width = m.width
    assert m.width == pytest.approx(3.7, abs=0.002)
    assert np.all(np.diff(m.route[:, 0]) > 0)
    assert np.all(m.route[:, 1] < m.stripe[:, 1])
    stripe = Route(m.stripe)
    assert Route(m.route).length == pytest.approx(m.route[-1, 0] - m.route[0, 0])
    offset = [stripe.project(x, y)[1] for x, y in m.route[10:-10:10]]
    np.testing.assert_allclose(offset, -width / 2, rtol=0, atol=0.005)
    assert Terrain.load(demo_tile / "terrain.npz").observed(*m.route.T).all()
    with np.load(demo_tile / "path.npz") as source:
        recorded = source["points"]
        delta = np.interp(recorded[:, 0], *m.route.T) - recorded[:, 1]
    np.testing.assert_allclose(delta, 0, atol=1e-6)


def test_lever_arm_and_independent_fix_checks():
    times = np.arange(0, 6, 0.025)
    path = np.column_stack([times * 8, times * 0, times * 0.002])
    lever = np.array([-0.56, 0, 1.76])
    rot = _rotation(-1.4)
    origin = np.array([537340.0, 4813192.0, 295.0])
    measured = path + lever
    measured[:, :2] = measured[:, :2] @ rot.T
    measured += origin
    overlap = np.flatnonzero((times > 0.2) & (times < times[-1] - 0.2))
    measured[overlap[::5], 0] += 1
    est, ref, summary = _register(times, path, times, measured, lever)
    np.testing.assert_allclose(est, rot, atol=1e-10)
    np.testing.assert_allclose(ref, origin, atol=1e-8)
    assert summary["xy_rms"] == pytest.approx(1.0)
    with pytest.raises(ValueError, match="coverage"):
        _register(times, path, times + 25, measured, lever)
    with pytest.raises(ValueError, match="baseline"):
        _register(times, path * 0, times, measured, lever)


def test_divider_check_blocks_are_excluded_from_corrections():
    pytest.importorskip("scipy")
    x = np.arange(100.0)
    lane = np.column_stack([x, np.zeros_like(x)])
    ids = x.astype(int)
    paint = np.column_stack([x[::1], np.full(len(x), 1.3)])
    noisy = paint.copy()
    noisy[(np.floor(x / 2) % 4) == 1, 1] += 1
    path = lane[15:-15]
    _, a, _, base = _lane(path, lane, ids, 3.7, paint)
    _, b, _, check = _lane(path, lane, ids, 3.7, noisy)
    np.testing.assert_allclose(a, b)
    assert base["median"] < 1e-6
    assert check["median"] == pytest.approx(1.0)
    with pytest.raises(ValueError, match="forward lane"):
        _lane(path, lane[::-1], ids, 3.7, paint)
