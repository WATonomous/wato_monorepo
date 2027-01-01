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
"""
Straight-line tests with something in the way.

EVE's stack only sees vehicles and pedestrians, so every obstacle is one of those. Each obstacle
has its own XML element, next to the `goal` and `limits` of the straight-line test. Distances are
measured along EVE's lane from its start.
"""

import carla
import py_trees

from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenariomanager.scenarioatomics.atomic_behaviors import (
    HandBrakeVehicle,
    Idle,
    StopVehicle,
    WaypointFollower,
)
from srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions import (
    DriveDistance,
    InTriggerDistanceToVehicle,
)
from srunner.scenariomanager.timer import GameTime

from agent_route import lane_point
from straight_line import StraightLine
from traffic_laws import AllowEmergencyBraking, Done, EventTest

SPAWN_HEIGHT_M = 0.6


class Walk(py_trees.behaviour.Behaviour):
    """
    Move a pedestrian straight ahead by setting its pose.

    In CARLA 0.10.0 a walker told to walk at 1.5 m/s moves at less than 0.1 m/s, so ScenarioRunner's
    KeepVelocity does not work. CARLA reports a velocity of 0 for a pedestrian moved like this.
    """

    def __init__(self, walker, speed_mps, distance_m, name="Walk"):
        super().__init__(name)
        self._walker = walker
        self._speed = speed_mps
        self._distance = distance_m
        self._start = None
        self._start_time = None

    def initialise(self):
        """Remember where the walk starts."""
        self._start = self._walker.get_transform()
        self._start_time = GameTime.get_time()

    def update(self):
        """Put the pedestrian where it should be by now."""
        walked = min(
            self._speed * (GameTime.get_time() - self._start_time), self._distance
        )
        location = self._start.location + self._start.get_forward_vector() * walked
        self._walker.set_transform(carla.Transform(location, self._start.rotation))
        if walked < self._distance:
            return py_trees.common.Status.RUNNING
        return py_trees.common.Status.SUCCESS


class ObstacleScenario(StraightLine):
    """Base for one obstacle, described by the XML element named in TAG."""

    TAG = None

    def _initialize_actors(self, config):
        self._settings = config.other_parameters[self.TAG]
        transform = self._obstacle_transform(config.trigger_points[0].location)
        transform.location.z += SPAWN_HEIGHT_M
        self._obstacle = CarlaDataProvider.request_new_actor(
            self._settings["model"], transform, rolename="scenario", tick=False
        )
        if self._obstacle is None:
            raise RuntimeError(f"Could not spawn {self._settings['model']}")
        self.other_actors.append(self._obstacle)
        self._obstacle_test = EventTest(self.ego_vehicles[0], name="ObstacleTest")

    def _setting(self, name):
        return float(self._settings[name])

    def _obstacle_transform(self, start):
        return lane_point(
            CarlaDataProvider.get_map(), start, self._setting("distance_m")
        ).transform

    def _eve_is_close(self):
        return InTriggerDistanceToVehicle(
            self._obstacle, self.ego_vehicles[0], self._setting("trigger_m")
        )

    def _allow_emergency_braking(self):
        """Has to run when the obstacle gets dangerous, see AllowEmergencyBraking."""
        return AllowEmergencyBraking(
            self._motion, self._obstacle, float(self._limits["along_mps2"])
        )

    def _extra_tests(self):
        return [self._obstacle_test]


class LeadCarStops(ObstacleScenario):
    """
    A car ahead drives off and brakes to a stop. Once EVE gets close, it waits and drives on.

    `lead` sets distance_m (start gap), speed_mps, drive_m (how far it drives before it brakes),
    brake (0 to 1), trigger_m (how close EVE has to get) and wait_s. None of this depends on how
    fast EVE drives, so EVE always meets a stopped car.
    """

    TAG = "lead"

    def _create_events(self):
        speed = self._setting("speed_mps")
        drive_off = py_trees.composites.Parallel(
            "DriveOff", policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE
        )
        drive_off.add_children(
            [
                WaypointFollower(self._obstacle, speed),
                DriveDistance(self._obstacle, self._setting("drive_m")),
            ]
        )
        return [
            drive_off,
            self._allow_emergency_braking(),
            StopVehicle(self._obstacle, self._setting("brake")),
            self._eve_is_close(),
            Done(self._obstacle_test),
            Idle(self._setting("wait_s")),
            WaypointFollower(self._obstacle, speed, name="DriveOn"),
        ]


class PedestrianCrosses(ObstacleScenario):
    """
    A pedestrian crosses EVE's lane from the right when EVE gets close.

    `pedestrian` sets distance_m, side_m (start, right of the lane centre), speed_mps, trigger_m
    and cross_m (how far to walk).
    """

    TAG = "pedestrian"

    def _obstacle_transform(self, start):
        lane = super()._obstacle_transform(start)
        location = lane.location + lane.get_right_vector() * self._setting("side_m")
        return carla.Transform(location, carla.Rotation(yaw=lane.rotation.yaw - 90.0))

    def _create_events(self):
        walk = Walk(
            self._obstacle, self._setting("speed_mps"), self._setting("cross_m")
        )
        return [
            self._eve_is_close(),
            self._allow_emergency_braking(),
            walk,
            Done(self._obstacle_test),
        ]


class BlockedLane(ObstacleScenario):
    """
    A vehicle stands in EVE's lane. EVE has to go around it, so leaving the lane is allowed.

    `blocker` sets distance_m.
    """

    TAG = "blocker"
    KEEPS_LANE = False

    def _create_events(self):
        return [HandBrakeVehicle(self._obstacle, 1), Done(self._obstacle_test)]
