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
Traffic-light and stop-sign tests: EVE drives straight across a junction.

Both start on a road that has the light or the sign. The `goal` element only needs `distance_m`,
`radius_m` and `timeout_s` here, because the way to the goal is never a plain straight lane.
"""

import carla

from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenariomanager.scenarioatomics.atomic_behaviors import (
    TrafficLightStateSetter,
)
from srunner.scenariomanager.scenarioatomics.atomic_criteria import (
    RunningRedLightTest,
    RunningStopTest,
)
from srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions import (
    InTriggerDistanceToLocation,
    StandStill,
)

from agent_route import straight_across_goal
from straight_line import StraightLine
from traffic_laws import Done, EventTest


class Junction(StraightLine):
    """Base for both tests. Lane markings end at a junction, so lane keeping is not checked."""

    KEEPS_LANE = False

    def _find_goal(self, start, goal):
        return straight_across_goal(
            CarlaDataProvider.get_map(), start, float(goal["distance_m"])
        )


class RedLight(Junction):
    """
    The light is red until EVE has waited in front of it, then it turns green.

    `light` sets near_m (how close EVE has to get to the stop line) and wait_s.
    """

    def _initialize_actors(self, config):
        self._settings = config.other_parameters["light"]
        start = config.trigger_points[0].location
        self._light, self._stop_line = self._next_light(start)
        self._event_test = EventTest(self.ego_vehicles[0], name="StoppedAtRedTest")
        # Without this, CARLA's own timing would turn the light green at any moment.
        self._light.set_state(carla.TrafficLightState.Red)
        self._light.freeze(True)

    def _next_light(self, start):
        """Return the light that EVE's lane leads to, and where its stop line is."""
        lane = CarlaDataProvider.get_map().get_waypoint(start)
        lights = CarlaDataProvider.get_all_actors().filter("traffic.traffic_light*")
        ahead = [
            (light, line.transform.location)
            for light in lights
            for line in light.get_stop_waypoints()
            if (line.road_id, line.lane_id) == (lane.road_id, lane.lane_id)
        ]
        if len(ahead) != 1:
            raise ValueError(f"Expected 1 light on EVE's lane, found {len(ahead)}")
        return ahead[0]

    def _create_events(self):
        ego = self.ego_vehicles[0]
        return [
            InTriggerDistanceToLocation(
                ego, self._stop_line, float(self._settings["near_m"])
            ),
            StandStill(ego, name="StopAtRed", duration=float(self._settings["wait_s"])),
            Done(self._event_test),
            TrafficLightStateSetter(self._light, carla.TrafficLightState.Green),
        ]

    def _extra_tests(self):
        return [RunningRedLightTest(self.ego_vehicles[0]), self._event_test]

    def remove_all_actors(self):
        """Give the lights their own timing back."""
        light = getattr(self, "_light", None)
        if light is not None:
            light.freeze(False)
            self._light = None
        super().remove_all_actors()


class StopSign(Junction):
    """EVE has to come to a full stop at the sign before it drives on."""

    def _extra_tests(self):
        return [RunningStopTest(self.ego_vehicles[0])]
