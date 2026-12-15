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
"""Clock-driven traffic and moving LiDAR occlusion on the Ring Road tile."""

from __future__ import annotations

import itertools
import json
import math

import numpy as np
import pytest

from watosim.terrain import Terrain
from watosim.tile_lidar import TileLidar
from watosim.tile_traffic import Traffic
from watosim.types import Pose


@pytest.fixture
def road(demo_tile):
    pytest.importorskip("scipy")
    from watosim.drive import Lane
    from watosim.tile_map import TileMap

    return Lane(TileMap(demo_tile).route), Terrain.load(demo_tile / "terrain.npz")


def _synthetic(tmp_path, barrier=None):
    pytest.importorskip("embreex")
    z = np.zeros((41, 41))
    Terrain([-20, -20], 1.0, z, np.ones_like(z, dtype=np.int32)).save(tmp_path / "terrain.npz")
    np.savez(
        tmp_path / "obstacles.npz",
        version=1,
        cells=np.empty((0, 3)),
        edge=0.2,
        curbs=np.empty((0, 2, 4)),
    )
    return TileLidar(tmp_path, barrier=barrier)


def _box(name, x, yaw=0.0, y=0.0, z=0.0):
    return {
        "id": name,
        "x": x,
        "y": y,
        "z": z,
        "yaw": yaw,
        "length": 4.0,
        "width": 1.0,
        "height": 3.0,
    }


def test_clock_rewind_and_modes(road):
    lane, ground = road
    assert Traffic(lane, ground, "off").at(0.0) == []
    for mode, expected in (
        ("lead", ["lead"]),
        ("crossing", ["walker"]),
        ("mixed", ["walker", "lead", "oncoming"]),
    ):
        traffic = Traffic(lane, ground, mode)
        first = traffic.at(0)
        assert [a["id"] for a in first] == expected
        assert json.loads(json.dumps(first, allow_nan=False)) == first
        assert traffic.at(5.5) != first
        assert traffic.at(0.0) == first
        first[0]["x"] += 1.0
        assert traffic.at(0) != first
    with pytest.raises(ValueError):
        Traffic(lane, ground, "other")
    for invalid in (-0.1, np.nan, np.inf):
        with pytest.raises(ValueError):
            Traffic(lane, ground, "crossing").at(invalid)


def test_crossing_timing_and_ground(road):
    lane, ground = road
    s = Traffic(lane, ground, "crossing")
    begin, start, mid, end = [s.at(t)[0] for t in (0, 2.95, 6.2, 11.45)]
    assert begin == start and end == s.at(20.0)[0]
    assert begin["vy"] == end["vy"] == 0.0
    assert begin["y"] < mid["y"] < end["y"]
    ref = lane.pose(68.0)
    assert [mid["x"], mid["y"]] == pytest.approx([ref.x, ref.y])
    assert mid["yaw"] == pytest.approx(ref.yaw + math.pi / 2)
    assert math.hypot(mid["vx"], mid["vy"]) == pytest.approx(1.36)
    assert s.at(6.45)[0]["phase"] == pytest.approx(math.pi / 2)
    for row in (begin, mid, end):
        assert row["z"] == pytest.approx(float(ground.height(row["x"], row["y"])))


def test_mixed_speeds_and_separation(road):
    lane, ground = road
    s = Traffic(lane, ground, "mixed")
    start = s.at(0)
    assert [start[1]["x"], start[2]["x"]] == pytest.approx([51, 120], abs=1e-4)
    assert [a["id"] for a in s.at(15)] == ["walker", "lead"]
    assert [a["id"] for a in s.at(28)] == ["walker"]
    # Heading and world velocity agree with the derivative along the lane.
    h = 0.001
    for a, b, c in zip(s.at(1.0 - h), s.at(1.0), s.at(1.0 + h), strict=True):
        for key in ("x", "y"):
            assert (c[key] - a[key]) / (2 * h) == pytest.approx(b["v" + key], abs=0.002)
    # Independent oriented rectangle test between each scripted pair.
    for t in np.arange(0, 12, 0.05):
        for a, b in itertools.combinations(s.at(t), 2):
            dx, dy = a["x"] - b["x"], a["y"] - b["y"]

            def separated(angle, a=a, b=b, dx=dx, dy=dy):
                gap = abs(dx * math.cos(angle) + dy * math.sin(angle))
                sizes = sum(
                    abs(math.cos(o["yaw"] - angle)) * o["length"]
                    + abs(math.sin(o["yaw"] - angle)) * o["width"]
                    for o in (a, b)
                )
                return gap > sizes / 2

            assert any(separated(o["yaw"] + turn) for o in (a, b) for turn in (0, math.pi / 2))
    centres = np.array([(a["x"], a["y"]) for t in np.arange(0, 23, 0.15) for a in s.at(t)])
    assert ground.observed(*centres.T).all()


def test_dynamic_first_surface_rotation_and_occlusion(tmp_path):
    lidar = _synthetic(tmp_path, barrier=(10, 0, 0, 2, 2, 3))
    lidar.rays = np.array([[1, 0, 0]], np.float32)
    p = Pose(0, 0, 0)
    near = _box("near", 6.0, math.pi / 4)
    far = _box("far", 8.0)
    behind = _box("behind", 14.0)
    # The closest face wins over both the other car and a static barrier.
    for actors in ([far, near], [near, far]):
        scan = lidar.capture(p, 25, actors)
        assert scan.time_ns == 25
        assert scan.points[0, 0] == pytest.approx(6 - math.sqrt(0.5))
    assert lidar.capture(p, 26, [far]).points[0, 0] == 6
    assert lidar.capture(p, 27, [behind]).points[0, 0] == 9
    assert lidar.capture(p, 28).points[0, 0] == 9
    # Exactly parallel to a face, outside and inside its Y extent.
    assert lidar.capture(p, 29, [_box("parallel", 6, y=0.51)]).points[0, 0] == 9
    assert lidar.capture(p, 30, [_box("parallel", 6, y=0.49)]).points[0, 0] == 4
    assert lidar.capture(p, 31, [_box("across", 6, math.pi / 2)]).points[0, 0] == 5.5
    q = Pose(0, 0, math.pi / 2)
    assert lidar.capture(q, 32, [_box("left", 0, math.pi / 2, y=6)]).points[0, 0] == 4
    assert not len(lidar.capture(q, 33).points)


def test_dynamic_contacts_use_both_headings_and_vertical_clearance(tmp_path):
    lidar = _synthetic(tmp_path)
    p = Pose(0, 0, 0)
    assert lidar.contacts(p, [_box("car", 3.5)]) == ("actor:car",)
    assert lidar.contacts(p, [_box("car", 3.5, math.pi / 2)]) == ()
    assert lidar.contacts(Pose(0, 0, math.pi / 2), [_box("car", 3.5)]) == ()
    assert lidar.contacts(p, [_box("car", 3.5, z=2.4)]) == ()
    with pytest.raises(ValueError):
        lidar.capture(p, 0, [_box("bad", 2.0, y=np.nan)])


def test_crossing_visible_then_clear(demo_tile, road):
    pytest.importorskip("embreex")
    lane, terrain = road
    from watosim.drive import corridor_distance

    lidar = TileLidar(demo_tile)
    traffic = Traffic(lane, terrain, "crossing")
    p = lane.pose(55.1)
    centre = traffic.at(6.2)
    direct = lidar.capture(p, 0)
    assert np.array_equal(direct.points, lidar.capture(p, 1, ()).points)
    for t in (0.0, 5.3, 6.2, 8.0):
        scan = lidar.capture(p, round(t * 1e9), traffic.at(t))
        near = corridor_distance(p, scan.points, lidar.above_ground(p, scan), lane.path(p))
        if t in (5.3, 6.2):
            assert 12.5 < near < 12.8
        else:
            assert near is None
    assert not lidar.contacts(lane.pose(65), centre)
    assert lidar.contacts(lane.pose(66), centre) == ("actor:walker",)
    assert not lidar.contacts(lane.pose(66), traffic.at(8.0))
