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
from srunner.scenariomanager.scenarioatomics.atomic_behaviors import (
    Idle,
    WaitForever,
)
from srunner.scenariomanager.scenarioatomics.atomic_criteria import (
    CollisionTest,
    Criterion,
    KeepLaneTest,
)
from srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions import (
    InTriggerDistanceToLocation,
    StandStill,
)
from srunner.scenarios.basic_scenario import BasicScenario

from agent_route import ResetStack, SendGoal, straight_lane_goal
from traffic_laws import Motion, traffic_law_tests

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


class BeginTest(py_trees.behaviour.Behaviour):
    """Put EVE back on its start pose and begin measuring its motion."""

    def __init__(self, ego, start, motion, name="BeginTest"):
        super().__init__(name)
        self._ego = ego
        self._start = start
        self._motion = motion

    def update(self):
        """EVE stands still already, so only its pose has to change."""
        self._ego.set_transform(self._start)
        self._motion.active = True
        return py_trees.common.Status.SUCCESS


class StraightLine(BasicScenario):
    """
    EVE starts from rest and has to reach a goal straight ahead in the same lane.

    The `goal` element in the XML config sets `distance_m`, `radius_m`, `max_bend_deg` and
    `timeout_s`. With `send="false"` EVE gets no goal, which shows that a parked EVE fails. The
    `limits` element sets the limits of the checks in traffic_laws.py.

    Scenarios with other actors extend this class, see changing_obstacles.py.
    """

    KEEPS_LANE = True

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
        self._goal = self._find_goal(config.trigger_points[0].location, goal)
        self._limits = config.other_parameters["limits"]
        self._motion = Motion(ego_vehicles[0])
        super().__init__(
            config.name,
            ego_vehicles,
            config,
            world,
            debug_mode,
            criteria_enable=criteria_enable,
        )

    def _find_goal(self, start, goal):
        return straight_lane_goal(
            CarlaDataProvider.get_map(),
            start,
            float(goal["distance_m"]),
            float(goal["max_bend_deg"]),
        )

    def _setup_scenario_trigger(self, config):
        # The default trigger waits for EVE to move. Starting at once lets a parked EVE fail.
        return None

    def _create_behavior(self):
        behavior = py_trees.composites.Sequence("StraightLine")
        # An earlier test in the same batch may have left its goal behind. EVE still creeps until
        # the reset takes effect, so it goes back to the start before anything is judged.
        ego = self.ego_vehicles[0]
        behavior.add_children(
            [
                ResetStack(),
                StandStill(ego, name="WaitForStandstill", duration=1.0),
                BeginTest(ego, self.config.trigger_points[0], self._motion),
            ]
        )
        if self._send_goal:
            # EVE was just moved to the start, so its stack needs a moment to see that.
            behavior.add_children([Idle(SETTLE_S), SendGoal(self._goal)])
        drive = InTriggerDistanceToLocation(
            ego, self._goal, self._radius_m, name="DriveToGoal"
        )
        events = self._create_events()
        if not events:
            behavior.add_child(drive)
            return behavior
        # Only reaching the goal ends the test, so the other actors wait once they are done.
        others = py_trees.composites.Sequence("OtherActors")
        others.add_children([*events, WaitForever()])
        together = py_trees.composites.Parallel(
            "Drive", policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE
        )
        together.add_children([drive, others])
        behavior.add_child(together)
        return behavior

    def _create_events(self):
        """Return what other actors do, in order, once EVE has its goal."""
        return []

    def _extra_tests(self):
        """Return the checks that only one kind of scenario needs."""
        return []

    def _create_test_criteria(self):
        ego = self.ego_vehicles[0]
        criteria = py_trees.composites.Parallel(
            "Test Criteria", policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ALL
        )
        criteria.add_children(
            [
                GoalReachedTest(ego, self._goal, self._radius_m),
                CollisionTest(ego, terminate_on_failure=True),
                *([KeepLaneTest(ego)] if self.KEEPS_LANE else []),
                *traffic_law_tests(ego, self._motion, self._limits),
                *self._extra_tests(),
            ]
        )
        return criteria

    def __del__(self):
        self.remove_all_actors()
