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
"""CPU contracts of the optional Jazzy bridge, including stale sensor behaviour."""

import math
from collections import Counter
from types import SimpleNamespace as NS

import numpy as np
import pytest

from watosim.types import Pose
from watosim.wato_pipeline import Feedback, WatoPlan, compose, costmap, planar_transform


def test_tf_order_and_ego_speed():
    r = math.sqrt(0.5)
    t = NS(rotation=NS(w=r, x=0, y=0, z=r), translation=NS(x=10, y=40))
    p = compose(planar_transform(t), (3, 2, math.pi * 0.75), 4.2)
    assert (p.x, p.y, p.yaw, p.speed) == pytest.approx((8, 43, -0.75 * math.pi, 4.2))


def test_costmap_coordinates_and_ground_rejection():
    cloud = np.array([[2, 1, 1], [2, 1, 1], [3, 2, 0], [1, 1, 3], [2, np.nan, 0], [-55, 1, 1]])
    grid = costmap(cloud, np.array([1, 1, 0.1, 3, 1, 1]), Pose(10.02, 5.01, math.pi / 2, 1), (0, 0))
    assert grid.shape == (160, 240) and grid.dtype == np.int8
    assert grid[35, 45] == 100 and np.count_nonzero(grid) == 1


@pytest.mark.parametrize("xy", [[[0, 0]], [[0], [1]], [[0, 0], [np.nan, 0]]])
def test_bad_waypoints_do_not_reach_native_planner(xy):
    planner = WatoPlan.__new__(WatoPlan)
    with pytest.raises(ValueError, match="waypoints"):
        planner(xy, Pose(0, 0, 0), np.zeros((10, 10), np.int8), (0, 0), 4.0)


def test_native_trajectory_brakes_for_occupied_cells():
    pytest.importorskip("wato_trajectory_msgs", reason="Requires the sourced EVE image")
    planner = WatoPlan()
    xy = [[x, 2.0] for x in range(1, 17)]
    pose = Pose(1.0, 2.0, 0.0, 3.0)
    grid = np.zeros((160, 240), np.int8)
    origin = (-2.0, -10.0)
    clear = planner(xy, pose, grid, origin, 4.0)
    assert clear[0] == 3.0 and clear[-1] == 4.0
    grid[54:67, 60:62] = 100  # Barrier at x = 10 m.
    blocked = planner(xy, pose, grid, origin, 4.0)
    assert blocked[0] < clear[0] and np.all(blocked[6:] == 0)


def test_feedback_refuses_moving_plan_without_recent_estimate_and_perception():
    f = Feedback.__new__(Feedback)
    f.count = Counter()
    f.pose = None
    sim = NS(tick=60)
    assert not f.update(sim, None)
    f.pose = Pose(0, 0, 0, 0)
    assert not f.update(sim, (650000000, None, None))
    assert f.count["waiting"] == f.count["stale_cloud"] == 1
