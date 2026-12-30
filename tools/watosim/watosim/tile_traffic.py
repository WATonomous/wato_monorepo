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
"""Time-indexed traffic scenarios in the reconstructed Ring Road frame."""

from __future__ import annotations

import math

import numpy as np

from .reactive import PRESETS, ReactiveTraffic, preset

MODES = ("off", "crossing", "lead", "mixed", *PRESETS)
LANE_WIDTH = 3.70
CAR_SIZE = (4.918214, 1.84912, 1.614012)
SUV_SIZE = (5.332267, 2.333138, 2.077804)
WALKER_SIZE = (0.50, 0.57, 1.76)


def _walk(seconds):
    """Signed displacement, walk speed and gait phase for a smooth crossing."""
    # Walk three strides to the lane centre, then five to the opposite sidewalk.
    stride = 1.36
    speed = 1.36
    ramp = 0.5
    t = seconds - (6.2 - 3 * stride / speed - ramp / 2)
    duration = 8 * stride / speed + ramp
    if t <= 0:
        return -3 * stride, 0.0, 0.0
    if t >= duration:
        return 5 * stride, 0.0, 0.0
    if t < ramp:
        velocity = speed * t / ramp
        distance = velocity * t / 2
    elif t > duration - ramp:
        remaining = duration - t
        velocity = speed * remaining / ramp
        distance = 8 * stride - velocity * remaining / 2
    else:
        velocity = speed
        distance = (t - ramp / 2) * speed
    return distance - 3 * stride, velocity, math.tau * ((distance / stride) % 1)


class Traffic:
    """Scripted clock queries and closed-loop, seeded road users."""

    def __init__(self, lane, terrain, mode="off", *, seed=0, scenario=None):
        self.world = None
        self.lane = lane
        self.terrain = terrain
        if isinstance(mode, dict):
            if scenario is not None:
                raise ValueError("Specify a single traffic scenario")
            scenario = mode
        if scenario is not None or mode in PRESETS:
            self.mode = "custom" if scenario is not None else mode
            spec = scenario if scenario is not None else preset(mode, seed)
            self.world = ReactiveTraffic(lane, terrain, spec)
            return
        if mode not in MODES:
            raise ValueError(f"Unknown traffic mode {mode!r}. Expected one of {MODES}")
        self.mode = mode
        self.tracks = []
        if mode in ("lead", "mixed"):
            self._track("lead", 51.0, 4.0, 0.0, "#205380")
        if mode == "mixed":
            self._track("oncoming", 120.0, -9.0, LANE_WIDTH, "#DBDCD8")

    def _track(self, name, start, speed, offset, color):
        # Arc length along each lane is independent of the tile X coordinate.
        # A separate table for the offset lane accounts for curvature.
        n = math.ceil((self.lane.end - self.lane.start) / 0.1)
        x = np.linspace(self.lane.start, self.lane.end, n + 1)
        heading = np.arctan(self.lane.spline(x, 1))
        u = x - offset * np.sin(heading)
        v = self.lane.spline(x) + offset * np.cos(heading)
        if (np.diff(u) <= 0).any() or not u[0] <= start <= u[-1]:
            raise ValueError(f"Track for {name} requires the full Ring Road tile")
        s = np.r_[0.0, np.cumsum(np.hypot(np.diff(u), np.diff(v)))]
        start_s = float(np.interp(start, u, s))
        self.tracks.append((name, start_s, speed, offset, color, x, s))

    def _actor(self, name, kind, x, y, yaw, size, speed, phase, color):
        z = float(self.terrain.height(x, y))
        if not math.isfinite(z):
            raise ValueError(f"Actor {name} outside the tile")
        length, width, height = size
        return {
            "id": name,
            "kind": kind,
            "x": x,
            "y": y,
            "z": z,
            "yaw": yaw,
            "length": length,
            "width": width,
            "height": height,
            "vx": speed * math.cos(yaw),
            "vy": speed * math.sin(yaw),
            "phase": phase,
            "color": color,
        }

    @property
    def signal(self):
        return self.world.signal if self.world else None

    def obey_signal(self, ego, target, reason):
        if self.world:
            return self.world.obey_signal(ego, target, reason)
        return target, reason

    def at(self, seconds, ego=None) -> list[dict]:
        """Fresh snapshots at nonnegative simulation time. Rewinding is deterministic."""
        seconds = float(seconds)
        if not math.isfinite(seconds) or seconds < 0:
            raise ValueError("Expected nonnegative finite simulation time")
        if self.world:
            return self.world.at(seconds, ego)
        actors = []
        if self.mode in ("crossing", "mixed"):
            ref = self.lane.pose(68.0)
            offset, speed, phase = _walk(seconds)
            yaw = ref.yaw + math.pi / 2
            x = ref.x + offset * math.cos(yaw)
            y = ref.y + offset * math.sin(yaw)
            actors.append(
                self._actor("walker", "pedestrian", x, y, yaw, WALKER_SIZE, speed, phase, "#FFAA31")
            )
        for name, start_s, speed, offset, color, xs, arc in self.tracks:
            s = start_s + speed * seconds
            if not 0.0 <= s <= arc[-1]:
                continue
            ref = self.lane.pose(float(np.interp(s, arc, xs)))
            x = ref.x - offset * math.sin(ref.yaw)
            y = ref.y + offset * math.cos(ref.yaw)
            yaw = ref.yaw if speed > 0 else math.remainder(ref.yaw + math.pi, math.tau)
            suv = name == "oncoming"
            model = "suv" if suv else "sedan"
            size = SUV_SIZE if suv else CAR_SIZE
            radius = 0.440995 if suv else 0.338682
            phase = (abs(speed) * seconds / radius) % math.tau
            actor = self._actor(name, "car", x, y, yaw, size, abs(speed), phase, color)
            actor["model"] = model
            actors.append(actor)
        return actors
