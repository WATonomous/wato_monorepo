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
"""One time base, with integer actuator and world deadlines on a 300 Hz grid."""

import math

from .types import Command, Imu, Pose

TICK_HZ = 60
WHEELBASE = 2.57
MAX_STEER = 0.54
TIMEOUT_NS = 500_000_000
BRAKE = Command(0.0, 0.0)


def limit(v, lo, hi):
    return min(hi, max(lo, v))


def stamp(tick):
    return tick * 1_000_000_000 // TICK_HZ


def propagate(p: Pose, imu: Imu, dt: float):
    """Midpoint step. Integrate signed yaw rate in radians per second."""
    v = max(0.0, p.speed + imu.accel * dt)
    travel = (p.speed + v) * dt * 0.5
    angle = p.yaw + imu.yaw_rate * dt * 0.5
    return Pose(
        p.x + travel * math.cos(angle), p.y + travel * math.sin(angle), p.yaw + imu.yaw_rate * dt, v
    )


class Vehicle:
    """Rate-limited Ackermann plant. Hold speed/steer requests between latch events."""

    def __init__(self, pose: Pose, *, full_stop=False):
        self.full_stop = full_stop
        self.pose = pose
        self.steering = 0.0
        self.accel = 0.0
        self._pending = BRAKE
        self._stamp = -TIMEOUT_NS - 1
        self.active = BRAKE
        self.quanta = 0
        self.latches = 0
        self.expired = True

    def submit(self, cmd: Command, time_ns: int):
        if not all(math.isfinite(v) for v in (cmd.speed, cmd.steer)):
            raise ValueError("Command must be finite")
        if time_ns < self._stamp or time_ns > self.quanta * 1_000_000_000 // 300:
            raise ValueError("Noncausal actuator command")
        self._pending = Command(
            limit(float(cmd.speed), 0, 25), limit(float(cmd.steer), -MAX_STEER, MAX_STEER)
        )
        self._stamp = time_ns

    def step(self):
        # 50 Hz is not a divisor of 60 Hz. Split a world step whenever a latch is due.
        start = self.pose
        stop = self.quanta + 5
        while self.quanta < stop:
            if self.quanta % 6 == 0:
                self.latches += 1
                self.expired = self.quanta * 1_000_000_000 // 300 - self._stamp >= TIMEOUT_NS
                self.active = BRAKE if self.expired else self._pending
            n = min(stop - self.quanta, 6 - self.quanta % 6)
            dt = n / 300
            p = self.pose
            self.steering += limit(self.active.steer - self.steering, -0.75 * dt, 0.75 * dt)
            target = limit((self.active.speed - p.speed) * 3.0, -6.0, 2.3)
            if self.full_stop and self.active.speed == 0 and p.speed > 0:
                # A proportional speed servo approaches zero asymptotically.
                # Maintain brake pressure through the final metre per second.
                target = min(target, -2.0)
            self.accel += limit(target - self.accel, -30.0 * dt, 30.0 * dt)
            dv = max(-p.speed, self.accel * dt)
            omega = (p.speed + dv * 0.5) * math.tan(self.steering) / WHEELBASE
            self.pose = propagate(p, Imu(dv / dt, omega), dt)
            self.quanta += n
        return Imu((self.pose.speed - start.speed) * TICK_HZ, (self.pose.yaw - start.yaw) * TICK_HZ)
