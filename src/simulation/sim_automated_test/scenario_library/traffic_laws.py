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
Reusable traffic-law and comfort checks, and how EVE's motion is measured for them.

The limits come from the `limits` element in the XML config. ScenarioRunner's MaxVelocityTest is
not used: it only keeps the last reading, so speeding passes if EVE slows down before the end.
"""

import math
from collections import deque

import py_trees

from srunner.scenariomanager.scenarioatomics.atomic_criteria import Criterion
from srunner.scenariomanager.timer import GameTime

# Acceleration is the change of speed over this time. One simulation frame is too noisy.
WINDOW_S = 0.5
STANDSTILL_MPS = 0.1


class Motion:
    """Speed, acceleration and jerk of one vehicle, shared by all checks on that vehicle."""

    def __init__(self, vehicle):
        self._vehicle = vehicle
        self._speeds = deque()
        self._accelerations = deque()
        self._time = None
        self._last_moving = 0.0
        self.speed = 0.0
        self.along = 0.0
        self.sideways = 0.0
        self.jerk = 0.0
        self.emergency = False
        # Set once the test begins. What EVE does before that is left over from an earlier test.
        self.active = False

    def measure(self):
        """Take one reading per simulation frame, however many checks ask for it."""
        time = GameTime.get_time()
        if not self.active or time == self._time:
            return
        self._time = time
        transform = self._vehicle.get_transform()
        velocity = self._vehicle.get_velocity()
        forward = transform.get_forward_vector()
        self.speed = velocity.x * forward.x + velocity.y * forward.y
        yaw = math.radians(transform.rotation.yaw)

        duration, (speed, old_yaw) = _look_back(self._speeds, time, (self.speed, yaw))
        if duration:
            turn = (yaw - old_yaw + math.pi) % (2 * math.pi) - math.pi
            self.along = (self.speed - speed) / duration
            self.sideways = self.speed * turn / duration
            duration, acceleration = _look_back(self._accelerations, time, self.along)
            if duration:
                self.jerk = (self.along - acceleration) / duration
        if self.speed >= STANDSTILL_MPS:
            self._last_moving = time
        elif time - self._last_moving > 2 * WINDOW_S:
            # Until now, the jerk still contained the braking itself.
            self.emergency = False

    def braking_needed(self, other):
        """Return the constant braking, in m/s^2, that stops this vehicle just before `other`."""
        own, others = self._vehicle.bounding_box.extent.x, other.bounding_box.extent.x
        gap = self._vehicle.get_location().distance(other.get_location()) - own - others
        return self.speed**2 / (2 * max(gap, 0.1))


def _look_back(history, time, value):
    """Add `value`; return (duration, oldest value) once `history` spans WINDOW_S, else 0."""
    history.append((time, value))
    while len(history) > 2 and time - history[1][0] >= WINDOW_S:
        history.popleft()
    duration = time - history[0][0]
    # The margin covers the rounding of CARLA's clock.
    return (duration if duration >= WINDOW_S - 1e-3 else 0.0), history[0][1]


class LimitTest(Criterion):
    """Fails for good once `read(motion)` goes over the limit. Reports the highest value."""

    def __init__(self, actor, motion, read, limit, units, name):
        super().__init__(name, actor)
        self._motion = motion
        self._read = read
        self.test_status = "SUCCESS"
        self.success_value = limit
        self.actual_value = 0.0
        self.units = units

    def update(self):
        """Compare the newest reading with the limit."""
        self._motion.measure()
        value = self._read(self._motion)
        self.actual_value = max(self.actual_value, round(value, 2))
        if value > self.success_value:
            self.test_status = "FAILURE"
        return py_trees.common.Status.RUNNING


def traffic_law_tests(actor, motion, limits):
    """Return the speed and comfort checks for the config's `limits` element."""

    def along(reading):
        # Emergency braking is exempt. Accelerating never is.
        return max(reading.along, 0.0 if reading.emergency else -reading.along)

    def jerk(reading):
        return 0.0 if reading.emergency else abs(reading.jerk)

    speed = float(limits["speed_mps"]) + float(limits["speed_tolerance_mps"])
    checks = [
        ("SpeedLimitTest", lambda m: m.speed, speed, "m/s"),
        ("AlongAccelerationTest", along, float(limits["along_mps2"]), "m/s^2"),
        (
            "SidewaysAccelerationTest",
            lambda m: abs(m.sideways),
            float(limits["sideways_mps2"]),
            "m/s^2",
        ),
        ("JerkTest", jerk, float(limits["jerk_mps3"]), "m/s^3"),
    ]
    return [
        LimitTest(actor, motion, read, limit, units, name)
        for name, read, limit, units in checks
    ]


class AllowEmergencyBraking(py_trees.behaviour.Behaviour):
    """
    Exempt EVE's braking if a hazard that just appeared is too close for comfortable braking.

    It is decided once, when the hazard appears, so that reacting late is no excuse. The exemption
    ends once EVE has stood still for a second.
    """

    def __init__(self, motion, hazard, comfortable_mps2, name="AllowEmergencyBraking"):
        super().__init__(name)
        self._motion = motion
        self._hazard = hazard
        self._comfortable = comfortable_mps2

    def update(self):
        """Compare the braking that is needed with the comfort limit."""
        needed = self._motion.braking_needed(self._hazard)
        self._motion.emergency = needed > self._comfortable
        print(
            f"Hazard appeared: stopping takes {needed:.1f} m/s^2, "
            f"emergency braking {'allowed' if self._motion.emergency else 'not allowed'}",
            flush=True,
        )
        return py_trees.common.Status.SUCCESS


class EventTest(Criterion):
    """Passes once a `Done` marks it. If the event never comes, an easy drive has to fail."""

    def __init__(self, actor, name):
        super().__init__(name, actor)
        self.test_status = "FAILURE"
        self.success_value = 1

    def update(self):
        """Keep running; `Done` sets the result."""
        return py_trees.common.Status.RUNNING


class Done(py_trees.behaviour.Behaviour):
    """Tell an EventTest that its event happened."""

    def __init__(self, test, name="EventDone"):
        super().__init__(name)
        self._test = test

    def update(self):
        """Pass the test."""
        self._test.test_status = "SUCCESS"
        self._test.actual_value = 1
        return py_trees.common.Status.SUCCESS
