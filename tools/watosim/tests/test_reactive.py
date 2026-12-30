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
"""Control, timing and sensor separation on the bundled Ring Road tile."""

import json
import math
from copy import deepcopy
from itertools import combinations

import numpy as np
import pytest

from watosim.dynamics import Vehicle, stamp
from watosim.gap_control import GapControl
from watosim.reactive import PRESETS, ReactiveTraffic, preset, validate
from watosim.terrain import Terrain
from watosim.tile_map import TileMap
from watosim.tile_traffic import Traffic
from watosim.types import Command, Pose


@pytest.fixture(scope="module")
def road(demo_tile):
    pytest.importorskip("scipy")
    from watosim.drive import Lane

    return Lane(TileMap(demo_tile).route), Terrain.load(demo_tile / "terrain.npz")


def test_scene_detaches_normalizes_and_validates():
    raw = {"actors": [{"id": "blue", "model": "sedan", "x": 50, "speed": 5.5}]}
    copy = deepcopy(raw)
    spec = validate(raw)
    assert raw == copy
    assert validate(json.loads(json.dumps(spec))) == spec
    spec["actors"][0]["x"] = 51
    assert raw == copy
    assert preset("fleet", 123) == preset("fleet", 123) != preset("fleet", 124)
    for bad in (
        {"version": 2},
        {"seed": True},
        {"actors": raw["actors"] * 2},
        {"actors": raw["actors"] * 33},
        {"signal": {"x": 23, "red": math.inf}},
        {"typo": []},
        {"seed": 2**32},
    ):
        with pytest.raises(ValueError):
            validate({**raw, **bad})
    for bad in (
        {"x": float("nan")},
        {"speed": 14},
        {"color": "red"},
        {"model": "invalid"},
        {"id": "?bad"},
        {"motion": "merge"},
        {"duration": 0.1},
        {"desired": 0.001},
    ):
        with pytest.raises(ValueError):
            validate({"actors": [{**raw["actors"][0], **bad}]})


@pytest.mark.parametrize("name", PRESETS)
def test_replay_and_grounded_vehicle_motion(name, road):
    from watosim.validation import separation

    world = Traffic(*road, mode=name, seed=101)
    origin = world.at(0)
    assert json.loads(json.dumps(origin, allow_nan=False)) == origin
    # The coarse requests still integrate all 60 Hz ticks.
    actors = None
    for n in range(1, 141):
        actors = world.at(n / 10)
        for a in actors:
            assert abs(a["steer"]) <= 0.54 and abs(a["heave"]) <= 0.012
            ground = road[1].height(a["x"], a["y"])
            assert a["z"] == pytest.approx(float(ground), abs=2.0e-6)
        for a, b in combinations(actors, 2):
            assert separation(a["x"], a["y"], a["yaw"], a["length"] / 2, a["width"] / 2, b) > 0
    assert world.at(0) == origin
    assert world.at(14.0) == actors
    assert Traffic(*road, preset(name, 101)).at(14) == actors


def test_ego_can_defer_a_crossing_or_merge(road):
    lane, _ = road
    a = ReactiveTraffic(*road, preset("reactive"))
    b = ReactiveTraffic(*road, preset("reactive"))
    assert a.at(3.5, lane.pose(60, speed=10))[-1]["behavior"] == "waiting"
    assert b.at(3.5, lane.pose(20, speed=4))[-1]["behavior"] == "crossing"
    assert a.at(4.1, lane.pose(82, speed=5))[-1]["behavior"] == "crossing"
    a = ReactiveTraffic(*road, preset("merge"))
    b = ReactiveTraffic(*road, preset("merge"))
    assert a.at(3, lane.pose(59, speed=4))[0]["behavior"] != "merge"
    changing = b.at(3, lane.pose(30, speed=4))[0]
    assert changing["behavior"] == "merge"
    assert abs(changing["steer"]) > 0.01
    assert abs(changing["roll"]) > 0.001


def test_brake_lamps_and_rear_following(road):
    lane, _ = road
    scene = {"actors": [{"id": "rear", "model": "sedan", "x": 40, "speed": 6}]}
    world = ReactiveTraffic(*road, scene)
    lead = lane.pose(55)
    follower = world.at(1.3, lead)[0]
    assert follower["brake"] and follower["accel"] < 0
    assert follower["pitch"] < 0 and follower["heave"] < 0
    assert world.at(8, lead)[0]["x"] < 50.0
    assert world.at(10, lane.pose(80))[0]["vx"] > 2.0


def test_scheduled_spawn_defers_when_blocked(road):
    scene = {"actors": [{"id": "timed", "model": "van", "x": 42, "spawn": 2}]}
    world = ReactiveTraffic(*road, scene)
    assert world.at(1.9) == []
    assert world.at(2.0, road[0].pose(42)) == []
    assert world.at(2.1, road[0].pose(70))[0]["id"] == "timed"


def test_signal_phase_hold_and_yellow_commit(road):
    lane, _ = road
    scene = {"actors": [], "signal": {"x": 70, "red": 8, "green": 10, "yellow": 2}}
    world = Traffic(*road, scene)
    assert world.signal["phase"] == "red" and not world.signal["walk"]
    world.at(2)
    assert world.signal["walk"]
    assert world.obey_signal(lane.pose(59, speed=8), 8.0, "normal") == (0.0, "red light")
    world.at(7)
    assert world.obey_signal(lane.pose(62), 8.0, "normal") == (0.0, "red light")
    world.at(8)
    assert world.signal["phase"] == "green"
    assert world.obey_signal(lane.pose(62), 8.0, "normal") == (8.0, "normal")
    world.at(18)
    assert world.signal["phase"] == "yellow"
    assert world.obey_signal(lane.pose(63, speed=8), 8.0, "normal") == (8.0, "normal")


def test_brake_hold_reaches_physical_zero_and_releases():
    plant = Vehicle(Pose(0, 0, 0, 6.2), full_stop=True)
    for i in range(150):
        plant.submit(Command(0.0, 0.0), stamp(i))
        plant.step()
    assert plant.pose.speed == 0.0
    parked = plant.pose
    for i in range(150, 170):
        plant.submit(Command(0.0, 0.0), stamp(i))
        plant.step()
    assert plant.pose == parked
    for i in range(170, 180):
        plant.submit(Command(3.0, 0.0), stamp(i))
        plant.step()
    assert plant.pose.speed > 0.0


@pytest.mark.parametrize("motion", ["approach", "leave", "fixed", "other_side"])
def test_lateral_motion_seen_before_lane_entry(motion):
    tracker = GapControl()
    path = np.array([[0.0, 0.0], [40.0, 0.0]])
    p = Pose(0, 0, 0, 10)
    for i in range(4):
        delta = {"approach": -0.14, "leave": 0.14, "fixed": 0.0, "other_side": -0.14}[motion]
        d = (2.5 + i * delta) * (-1 if motion == "other_side" and i >= 2 else 1)
        xyz = np.array([[14.0 + j * 0.04, d, 1.0] for j in range(5)])
        tracker.observe_sides(i * 100_000_000, p, xyz, xyz[:, 2], path)
        tracker.observe(i * 100_000_000, None)
    speed, reason = tracker.plan(p, None, 10)
    if motion == "approach":
        assert (speed, reason) == (0.0, "yielding")
        assert tracker.entry_x == 14.0
    else:
        assert tracker.entry_x is None and speed == 10.0
