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
import math
import os
from dataclasses import replace

import numpy as np
import pytest

from watosim.cli import run
from watosim.dynamics import Vehicle, stamp
from watosim.evaluation import clearance
from watosim.perception import LocalWorld
from watosim.record import load_replay
from watosim.runtime import Options, Simulator
from watosim.scenario import Scenario
from watosim.sensing import Lidar
from watosim.types import Body, Command, Pose


def test_paired_run_avoids_collision_then_drives_on():
    scene = Scenario.load("crossing")
    opts = Options()
    a = run(scene, opts, None)
    b = run(scene, opts, None, policy="constant")
    assert not a["contacts_ns"] and a["progress_m"] > 37
    assert a["first_yield_ns"] < b["contacts_ns"]["bike"]
    assert a["minimum_clearance_m"]["bike"] > 0.2
    assert a["lidar_sha256"] != b["lidar_sha256"]


def test_route_and_empty_van():
    scene = Scenario.load("ringroad-crossing", duration=4.0)
    assert scene.route.loop and 2700 < scene.route.length < 2800
    assert np.allclose(scene.route.sample(0), scene.route.sample(scene.route.length))
    van_only = replace(scene, actors=scene.actors[:1])
    assert run(van_only, Options(), None)["first_yield_ns"] is None


def test_capture_time_delivery_and_dropouts():
    s = Scenario.load("empty", duration=1.4, delay=3)
    sim = Simulator(s, Options(dropout=(0.35, 1.12)))
    frames = list(sim.frames())
    assert frames[3].scan.time_ns == 0 and frames[3].time_ns == 50_000_000
    assert frames[7].scan.time_ns == stamp(4)
    assert frames[52].plan.reason == "no_fresh_scan"
    assert frames[-1].plan.reason == "cruise"
    assert sim.vehicle.latches == 70
    with pytest.raises(RuntimeError):
        list(sim.frames())


def test_expiry_is_not_refreshed_by_repetition():
    v = Vehicle(Pose(0, 0, 0, 4))
    v.submit(Command(4, 0), 0)
    for _ in range(30):
        v.step()
    assert not v.expired
    v.step()
    assert v.expired and v.active.speed == 0
    for _ in range(29):
        v.step()
    assert v.pose.speed < 2 and v.latches == 50
    with pytest.raises(ValueError):
        v.submit(Command(math.nan, 0), 0)
    with pytest.raises(ValueError):
        v.submit(Command(0, 0), stamp(61))


def test_occlusion_and_no_label_channel():
    p = Pose(0, 0, 0)
    one = Body("x", "van", Pose(9, 0, 0), 4, 3, 3)
    hidden = Body("unknown", "cyclist", Pose(19, 0, 0), 2, 1, 1.7)
    lidar = Lidar(0, noise=0)
    clean = lidar.capture(p, (one,), 0)
    both = lidar.capture(p, (hidden, one), 0)
    assert clean.points.shape[1] == 4
    assert np.array_equal(clean.points, both.points)
    assert not np.array_equal(clean.points, lidar.capture(p, (hidden,), 0).points)
    model = LocalWorld()
    model.observe(both, p)
    grid = model.occupancy(p, 0)
    assert grid[80, 90] == 0 and grid[80, 130] == -1 and 100 in grid
    assert np.all(model.occupancy(p, 0.5) == -1)
    with pytest.raises(ValueError):
        model.observe(both, p)


def test_exact_replay_including_command_drop(tmp_path):
    s = Scenario.load("crossing", duration=1.1)
    case = tmp_path / "run"
    a = run(
        s,
        Options(),
        case,
        policy="recorded",
        external=lambda i: Command(4, 0.05) if i == 1 else None,
    )
    scene, drop, commands = load_replay(case)
    b = run(scene, Options(dropout=drop), None, policy="recorded", external=commands)
    assert a == b
    with pytest.raises(ValueError):
        run(s, Options(), case)


def test_oriented_contact():
    a = Body("a", "car", Pose(0, 0, 0), 4, 2, 1)
    b = replace(a, id="b", pose=Pose(0, 3, math.pi / 2))
    assert clearance(a, b) == pytest.approx(0, abs=1e-9)
    assert clearance(a, replace(b, pose=Pose(0, 4, math.pi / 2))) == pytest.approx(1.0)


@pytest.mark.skipif(
    not os.getenv("WATOSIM_NATIVE"), reason="Set WATOSIM_NATIVE to the CMake library path"
)
def test_native_rays_match_numpy():
    s = Scenario.load("ringroad-crossing")
    a, b = Lidar(37), Lidar(37, os.environ["WATOSIM_NATIVE"])
    for t in [0.0, 1.0, 2.0, 3.0, 4.0]:
        p = s.route.pose(43 + 7 * t)
        actors = tuple(x.at(t) for x in s.actors)
        np.testing.assert_allclose(
            a.capture(p, actors, 0).points, b.capture(p, actors, 0).points, atol=1e-5
        )
