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
"""Mixed traffic behavior on the editable tile."""

import math

import pytest

from watosim.dynamics import TICK_HZ
from watosim.reactive import ReactiveTraffic, preset, validate
from watosim.terrain import Terrain
from watosim.tile_map import TileMap


@pytest.fixture(scope="module")
def road(demo_tile):
    from watosim.drive import Lane

    return Lane(TileMap(demo_tile).route), Terrain.load(demo_tile / "terrain.npz")


def test_approach_validation_and_legacy_serialization():
    walker = {"model": "pedestrian", "id": "walker", "x": 65}
    old = validate({"actors": [walker]})
    assert "approach" not in old["actors"][0]
    assert validate({"actors": [dict(walker, approach=0)]}) == old
    for bad in (
        {"approach": True},
        {"approach": math.nan},
        {"approach": -1.5},
        {"approach": 70},
        {"approach": -58},
        {"approach": 5, "model": "sedan", "motion": "cross"},
        {"approach": 5, "model": "cyclist", "motion": "lane"},
    ):
        with pytest.raises(ValueError):
            validate({"actors": [{**walker, **bad}]})
    # A rider waiting to turn occupies a full bicycle length along the path.
    rider = dict(walker, model="cyclist", motion="cross", approach=4)
    with pytest.raises(ValueError, match="Overlapping spawns"):
        validate({"actors": [rider, dict(rider, id="second", x=66)]})


@pytest.mark.parametrize("model", ["commuter", "cyclist"])
def test_turn_from_sidewalk_waits_for_ego_and_follows_bend(road, model):
    actor = next(a for a in preset("dynamic")["actors"] if a["model"] == model)
    world = ReactiveTraffic(*road, {"actors": [actor]})
    first = world.at(1)[0]
    assert first["behavior"] == "approaching" and first["vx"] * actor["approach"] > 0
    blocked = world.at(6, road[0].pose(65, speed=8))[0]
    assert blocked["behavior"] == "waiting" and blocked["vx"] == blocked["vy"] == 0
    last = blocked
    turn = 0
    for tick in range(1, 11 * TICK_HZ):
        state = world.at(6 + tick / TICK_HZ)[0]
        angle = math.remainder(state["yaw"] - last["yaw"], math.tau)
        assert abs(angle) < 0.04
        assert math.hypot(state["x"] - last["x"], state["y"] - last["y"]) < 0.07
        turn += angle
        last = state
        if tick == TICK_HZ:
            assert state["behavior"] == "crossing"
            if model == "cyclist":
                assert state["steer"] > 0.4
    assert turn == pytest.approx(math.pi / 2, abs=0.05)
    assert last["behavior"] == "arrived" and last["vx"] == last["vy"] == 0
    lane_x = actor["x"] + actor["approach"]
    goal = road[0].pose(lane_x, offset=actor["target_offset"])
    assert (last["x"], last["y"]) == pytest.approx((goal.x, goal.y), abs=0.02)


def test_sidewalk_queue_and_conflicting_crossings(road):
    leader = {"id": "leader", "model": "pedestrian", "x": 66, "delay": 5}
    walker = dict(leader, id="follower", x=62, approach=8, delay=0)
    queue = ReactiveTraffic(*road, {"actors": [leader, walker]})
    assert queue.at(4)[1]["behavior"] == "yield"
    assert queue.at(4)[1]["vx"] == 0
    assert queue.at(10)[1]["behavior"] == "crossing"

    # Simultaneous requests are resolved in stable order. Once the first
    # pedestrian clears the second user's path, the waiting pedestrian starts.
    left = dict(leader, id="a", approach=4, offset=-4, target_offset=8)
    right = dict(leader, id="b", x=74, approach=-4, offset=5, target_offset=-2)
    for actors in ([left, right], [right, left]):
        world = ReactiveTraffic(*road, {"actors": actors})
        states = {a["id"]: a["behavior"] for a in world.at(6)}
        assert states == {"a": "crossing", "b": "waiting"}
        final = {a["id"]: a["behavior"] for a in world.at(16)}
        assert final == {"a": "arrived", "b": "crossing"}


def test_signal_must_leave_time_to_finish_turn_and_cross(road):
    rider = preset("dynamic")["actors"][-1]
    # At t=5, only 5 s of red remain. Wait for a full cycle.
    light = {"x": 70, "red": 10, "green": 6, "yellow": 2}
    world = ReactiveTraffic(*road, {"actors": [rider], "signal": light})
    assert world.at(8)[0]["behavior"] == "waiting"
    assert world.at(19)[0]["behavior"] == "crossing"
    assert world.at(27)[0]["behavior"] == "arrived"


def test_dynamic_auto_queues_crosses_and_releases(demo_tile):
    from watosim.drive import TileDrive
    from watosim.validation import Score

    sim = TileDrive(demo_tile, traffic="dynamic")
    score = Score()
    events = set()
    for _ in range(21 * TICK_HZ):
        command = sim.control()
        ego = sim.vehicle.pose
        score.observe(
            ego,
            sim.actors,
            sim.signal,
            sim.plan.reason,
            command.speed,
            sim.near,
            sim.imu.accel,
            sim.contacts,
        )
        events.update((a["id"], a["behavior"]) for a in sim.actors)
        if sim.tick == 10 * TICK_HZ:
            assert sim.signal["phase"] == "red" and ego.speed == 0
            queue = [a for a in sim.actors if a["id"] in ("sedan", "van")]
            assert len(queue) == 2 and all(a["brake"] and a["vx"] == 0 for a in queue)
        assert not sim.finished
        sim.advance()
    assert {
        ("sedan", "yield"),
        ("van", "follow"),
        ("cyclist", "waiting"),
        ("cyclist", "arrived"),
        ("commuter", "arrived"),
    } <= events
    assert not score.issues and score.stops == 1
    assert sim.signal["phase"] == "green" and sim.vehicle.pose.speed > 6
    assert sim.vehicle.pose.x > sim.signal["cross_x"] + 20
