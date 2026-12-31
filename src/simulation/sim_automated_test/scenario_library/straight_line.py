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
"""Straight-line test: EVE drives a set distance along one lane, without a crash."""

import py_trees

from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenariomanager.scenarioatomics.atomic_behaviors import Idle
from srunner.scenariomanager.scenarioatomics.atomic_criteria import (
    CollisionTest,
    Criterion,
    KeepLaneTest,
)
from srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions import (
    InTriggerDistanceToLocation,
)
from srunner.scenarios.basic_scenario import BasicScenario

from agent_route import SendGoal, straight_lane_goal

SETTLE_S = 2.0


class GoalReachedTest(Criterion):
    """
    Passes only once the actor is inside the goal radius.

    ScenarioRunner's ReachedRegionTest is not used: when a run times out, it turns an
    unreached goal into a success.
    """

    def __init__(self, actor, goal, radius_m, name="GoalReachedTest"):
        super().__init__(name, actor)
        self._goal = goal
        self.test_status = "FAILURE"
        self.success_value = radius_m
        self.actual_value = None
        self.units = "m"

    def update(self):
        """Record the distance left to the goal."""
        location = CarlaDataProvider.get_location(self.actor)
        if location is not None and self.test_status != "SUCCESS":
            distance = location.distance(self._goal)
            self.actual_value = round(distance, 2)
            if distance < self.success_value:
                self.test_status = "SUCCESS"
        return py_trees.common.Status.RUNNING


class StraightLine(BasicScenario):
    """
    EVE starts from rest and has to reach a goal straight ahead in the same lane.

    The `goal` element in the XML config sets `distance_m`, `radius_m`, `max_bend_deg` and
    `timeout_s`. With `send="false"` EVE gets no goal, which shows that a parked EVE fails.
    """

    def __init__(
        self,
        world,
        ego_vehicles,
        config,
        randomize=False,
        debug_mode=False,
        criteria_enable=True,
        timeout=60,
    ):
        goal = config.other_parameters["goal"]
        self.timeout = float(goal.get("timeout_s", timeout))
        self._radius_m = float(goal["radius_m"])
        self._send_goal = goal.get("send", "true") == "true"
        self._goal = straight_lane_goal(
            CarlaDataProvider.get_map(),
            config.trigger_points[0].location,
            float(goal["distance_m"]),
            float(goal["max_bend_deg"]),
        )
        super().__init__(
            config.name,
            ego_vehicles,
            config,
            world,
            debug_mode,
            criteria_enable=criteria_enable,
        )

    def _setup_scenario_trigger(self, config):
        # The default trigger waits for EVE to move. Starting at once lets a parked EVE fail.
        return None

    def _create_behavior(self):
        behavior = py_trees.composites.Sequence("StraightLine")
        if self._send_goal:
            # EVE was just moved to the start, so its stack needs a moment to see that.
            behavior.add_children([Idle(SETTLE_S), SendGoal(self._goal)])
        behavior.add_child(
            InTriggerDistanceToLocation(
                self.ego_vehicles[0], self._goal, self._radius_m, name="DriveToGoal"
            )
        )
        return behavior

    def _create_test_criteria(self):
        ego = self.ego_vehicles[0]
        criteria = py_trees.composites.Parallel(
            "Test Criteria", policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ALL
        )
        criteria.add_children(
            [
                GoalReachedTest(ego, self._goal, self._radius_m),
                CollisionTest(ego, terminate_on_failure=True),
                KeepLaneTest(ego),
            ]
        )
        return criteria

    def __del__(self):
        self.remove_all_actors()
