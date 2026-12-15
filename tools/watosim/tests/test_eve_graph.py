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
"""Offline tests for registration, traffic evidence and loss of ROS feedback."""

import math
from collections import Counter
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("scipy")
pytest.importorskip("embreex")
from watosim.drive import TileDrive
from watosim.eve_graph import Eve
from watosim.eve_observer import ScanMap, lamp
from watosim.types import Pose


@pytest.fixture(scope="module")
def sim(demo_tile):
    return TileDrive(demo_tile, traffic="junction", mesh_lidar=True, speed=6.0)


def test_map_correction_does_not_need_truth(sim):
    m = ScanMap(sim.lidar.obstacles, sim.lidar.edge, sim.lidar.terrain.height)
    q = sim.spawn
    p = Pose(q.x + 0.24, q.y - 0.18, q.yaw + 0.006, 1.0)
    result = m.register(p, sim.last_scan.points)
    assert result.accepted and result.matches > 100
    assert math.hypot(result.pose.x - q.x, result.pose.y - q.y) < 0.16
    assert result.pose.speed == p.speed
    raw = np.full((1024, 4), np.nan)
    for invalid in (
        np.empty((0, 4)),
        raw,
        sim.last_scan.points[:21],
        np.tile([4.0, 7.0, 1.0, 0.0], (250, 1)),
    ):
        r = m.register(p, invalid)
        assert not r.accepted and r.pose == p


def test_lamp_ignores_schedule():
    pose = Pose(0.0, 0.0, 0.0)
    dummy = {"x": 10.0, "y": 0.0, "z": 0.0, "yaw": math.pi, "phase": "green"}
    image = np.zeros((512, 640, 3), np.uint8)
    assert lamp(image, pose, 0.0, dummy) == "unknown"
    image[167:183, 314:331] = [232, 18, 19]
    assert lamp(image, pose, 0.0, dummy) == "red"
    image.fill(0)
    image[215:232, 314:331] = [2, 237, 89]
    dummy["phase"] = "red"
    assert lamp(image, pose, 0.0, dummy) == "green"
    assert lamp(image, Pose(11.0, 0.0, 0.0), 0.0, dummy) == "unknown"
    assert lamp(None, pose, 0.0, dummy) == "unknown"


def test_remove_map_points_and_recover_unmapped_object(sim):
    m = ScanMap(sim.lidar.obstacles, sim.lidar.edge, sim.lidar.terrain.height)
    q = sim.spawn
    xyz = np.array([[x, 0, z] for x in np.arange(7, 8, 0.1) for z in np.arange(0.4, 1.7, 0.15)])
    boxes = m.boxes(q, xyz, xyz[:, 2])
    assert len(boxes) == 1 and boxes[0][1][2] > 0.9
    assert not m.boxes(q, xyz, xyz[:, 2] * 0.0)
    assert not m.boxes(q, xyz[:0], xyz[:0, 2])


def gate():
    r = Eve.__new__(Eve)
    r.tick = r.last_fix = r.last_tracks = r.last_cam = r.last_bt = 60
    r.route = SimpleNamespace(light={"stop_x": 20.0})
    r.count = Counter(routes_served=1)
    r.committed = False
    r.braking_for_light = False
    r.green_frames = 2
    r.walls = {}
    r.mode = "follow route"
    r.light = "green"
    return r


@pytest.mark.parametrize("attribute", ("last_fix", "last_tracks", "last_bt", "last_cam"))
def test_missing_feedback_near_line_stops(attribute):
    g = gate()
    setattr(g, attribute, 0)
    assert g.reason(Pose(15, 0, 0)) and not g.committed


def test_stop_wall_and_observed_lamp_are_both_required():
    g = gate()
    g.walls[1] = 20.0
    p = Pose(14, 0, 0)
    assert g.reason(p) == "WATO stop wall"
    g.walls.clear()
    for unknown in ["red", "yellow", "unknown"]:
        g.light = unknown
        assert g.reason(p) == "camera signal hold"
    g.light = "green"
    assert not g.reason(p) and g.committed
    g.light = "unknown"
    assert not g.reason(Pose(20.0, 0.0, 0.0))
    g.mode = "standby"
    assert g.reason(p)


def test_wato_zones_follow_the_estimated_vehicle_frame():
    from watosim.eve_graph import zones_for

    p = Pose(15, 20, math.pi / 2)
    assert "overtake_front" in zones_for(p, 15, 25)
    assert "overtake_front" not in zones_for(p, 20, 20)
    assert "left_lane_change_corridor" in zones_for(p, 12, 25)
    assert "right_lane_change_corridor" in zones_for(p, 18, 25)
    assert "left_blind_spot" in zones_for(p, 10, 15)
    assert "right_blind_spot" in zones_for(p, 20, 15)
    assert not zones_for(p, 100, 200)


def test_red_stop_does_not_creep_as_braking_distance_shrinks():
    g = gate()
    g.light = "red"
    g.green_frames = 0
    g.walls[1] = 20.0
    assert g.reason(Pose(9.5, 0, 0, 6.0)) == "WATO stop wall"
    assert g.reason(Pose(12.0, 0, 0, 0.0)) == "WATO stop wall"
    g.walls.clear()
    g.light = "green"
    g.green_frames = 1
    assert g.reason(Pose(12.0, 0, 0, 0.0)) == "camera signal hold"
    g.green_frames = 2
    assert not g.reason(Pose(12.0, 0, 0, 0.0))
    assert not g.braking_for_light
