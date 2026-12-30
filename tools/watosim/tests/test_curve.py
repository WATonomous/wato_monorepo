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
"""Run the actual rate-limited vehicle around Ring Road's tight return loop."""

from dataclasses import replace

import numpy as np
import pytest

from watosim.autonomy import Planner
from watosim.perception import LocalWorld
from watosim.route import Route
from watosim.runtime import Simulator
from watosim.scenario import Scenario
from watosim.types import Scan


def test_gentle_arc_respects_lateral_acceleration_limit():
    radius = 12.5  # 0.08 / m, below the old 0.09 threshold.
    angles = np.linspace(0, 3.0, 751)
    route = Route(radius * np.column_stack([np.sin(angles), 1 - np.cos(angles)]))
    model = LocalWorld()
    model.last = 0.0
    plan = Planner(route, speed_limit=12.0).plan(route.pose(0), model, 0.0)
    assert plan.target_speed**2 / radius == pytest.approx(2.25, rel=1e-3)


def test_ringroad_hairpin_visits_both_legs(monkeypatch):
    scenario = Scenario.load("ringroad", duration=45)
    route = scenario.route
    sim = Simulator(replace(scenario, ego=route.pose(2580.0, speed=scenario.cruise)))

    # Isolate path tracking from lidar throughput. Preserve capture times,
    # queue latency, planner deadlines, IMU integration and actuator limits.
    empty = np.empty((0, 4), dtype=np.float32)
    monkeypatch.setattr(sim.lidar, "capture", lambda pose, bodies, ns: Scan(ns, empty))

    # Evaluate against the original unsmoothed map. Nearest-point tracking
    # previously jumped from 2625 m to 2742 m, bypassing this entire branch.
    marks = iter([2650.0, 2686.0, 2710.0, 2750.0, 10.0])
    next_mark = next(marks)
    worst = 0.0
    for frame in sim.frames():
        s, d = route.project(frame.ego.x, frame.ego.y)
        worst = max(worst, abs(d))
        if next_mark is not None and abs(s - next_mark) < 1.0:
            next_mark = next(marks, None)
    assert next_mark is None, f"Skipped the route at {next_mark} m"
    assert worst < 2.65
