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
"""Run against two real SUMO processes. No mock dynamics or prebuilt network."""

import math
import shutil
from pathlib import Path

import pytest

from watosim.scenario import Scenario
from watosim.sumo import SumoTraffic
from watosim.types import Body, Pose


def require_sumo():
    pytest.importorskip("traci")
    pytest.importorskip("sumolib")
    if not all(shutil.which(name) for name in ("sumo", "netconvert")):
        pytest.skip("Install the SUMO extra and activate its environment")


def test_sumo_braking_changes_only_following_traffic():
    require_sumo()
    scenario = Scenario.load("sumo")
    assert scenario.traffic == "sumo"
    actors = tuple(a.body for a in scenario.actors)
    args = scenario.route.points, scenario.ego, actors, scenario.seed
    with SumoTraffic(*args) as cruise, SumoTraffic(*args) as braking:
        folders = [Path(w._tmp.name) for w in (cruise, braking)]
        processes = [w._proc for w in (cruise, braking)]
        assert folders[0] != folders[1]
        for tick in range(1, 241):
            t = tick / 60
            u = min(t, 2.0)
            current = Pose(6 * u - 1.5 * u**2, 0, 0, 6 - 3 * u)
            free = cruise.step(Pose(6 * t, 0, 0, 6))
            stopped = braking.step(current)
            # SUMO's front bumper and clock must align even at non-integer ms ticks.
            assert braking._conn.vehicle.getPosition("ego") == pytest.approx((current.x + 2.1, 0))
            assert braking._conn.vehicle.getSpeed("ego") == pytest.approx(current.speed)
            elapsed = braking._conn.simulation.getTime() - braking._start_ms / 1000
            assert abs(elapsed - t) <= 0.0005
        assert [a.id for a in stopped] == ["front", "following"]
        assert stopped[0] == free[0]  # leading car has no reason to react
        assert stopped[0].pose.speed > actors[0].pose.speed
        assert stopped[1].pose.speed < 1 < free[1].pose.speed
        assert free[1].pose.x - stopped[1].pose.x > 8
        assert stopped[1].pose.x + stopped[1].length / 2 < current.x - 2.1
    assert all(p.poll() == 0 for p in processes)
    assert not any(f.exists() for f in folders)


def test_sumo_northbound_pose_and_front_bumper():
    require_sumo()
    north = math.pi / 2
    car = Body("other", "car", Pose(3, 24, north, 4), 4.4, 1.8, 1.5)
    with SumoTraffic(((3, -40), (3, 0), (3, 220)), Pose(3, 0, north, 6), (car,), 12) as traffic:
        (body,) = traffic.step(Pose(3, 0.1, north, 6))
        assert body.pose.x == pytest.approx(3)
        assert body.pose.y == pytest.approx(24 + 4 / 60, abs=0.003)
        assert body.pose.yaw == pytest.approx(north)
        assert traffic._conn.vehicle.getPosition("ego") == pytest.approx((3, 2.2))


def test_sumo_rejects_bent_road_before_launch():
    with pytest.raises(ValueError, match="straight"):
        SumoTraffic(((0, 0), (10, 0), (10, 10)), Pose(0, 0, 0), (), 10)
