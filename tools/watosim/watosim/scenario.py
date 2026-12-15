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
"""Load versioned JSON and turn route-relative positions into a world snapshot."""

import json
import math
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

from .route import RING_ROAD, Route, lanelets
from .types import Body, Pose

SCENARIOS = Path(__file__).parent / "scenarios"
SHAPE = {
    "van": (5.2, 2.0, 2.6),
    "car": (4.4, 1.82, 1.54),
    "cyclist": (1.7, 0.67, 1.76),
    "pedestrian": (0.6, 0.6, 1.74),
}


def finite(value, low, high):
    x = float(value)
    if not low <= x <= high:
        raise ValueError(f"Expected value in [{low},{high}], got {value}")
    return x


@dataclass(frozen=True)
class Actor:
    body: Body
    start: float
    stop: float

    def at(self, t: float) -> Body:
        p = self.body.pose
        travel = p.speed * max(0.0, min(self.stop, t) - self.start)
        speed = p.speed if self.start <= t < self.stop else 0.0
        return replace(
            self.body,
            pose=Pose(p.x + travel * math.cos(p.yaw), p.y + travel * math.sin(p.yaw), p.yaw, speed),
        )


@dataclass(frozen=True)
class ProfileActor(Actor):
    """Piecewise linear speed along a fixed heading, in seconds after start."""

    speed_profile: tuple[tuple[float, float], ...]

    def __post_init__(self):
        if not self.speed_profile or self.speed_profile[0] != (0.0, self.body.pose.speed):
            raise ValueError("Speed profile must start at time zero with actor speed")
        previous = -1
        for time, speed in self.speed_profile:
            if not previous < time <= 3600 or not 0 <= speed <= 30:
                raise ValueError("Expected increasing profile times and speeds in [0,30]")
            previous = time

    def at(self, t: float) -> Body:
        p = self.body.pose
        elapsed = max(0.0, min(self.stop, t) - self.start)
        distance = 0.0
        t0, v0 = self.speed_profile[0]
        for t1, v1 in self.speed_profile[1:]:
            if elapsed < t1:
                break
            distance += (t1 - t0) * (v0 + v1) / 2
            t0, v0 = t1, v1
        else:
            t1, v1 = t0 + 1.0, v0  # hold last speed
        speed = v0 + (v1 - v0) * (elapsed - t0) / (t1 - t0)
        distance += (elapsed - t0) * (v0 + speed) / 2
        x, y = p.x + distance * math.cos(p.yaw), p.y + distance * math.sin(p.yaw)
        return replace(
            self.body, pose=Pose(x, y, p.yaw, speed if self.start <= t < self.stop else 0.0)
        )


def make_actor(body, start, stop, data):
    if "speed_profile" in data:
        profile = tuple((float(t), float(v)) for t, v in data["speed_profile"])
        return ProfileActor(body, start, stop, profile)
    return Actor(body, start, stop)


@dataclass(frozen=True)
class Scenario:
    name: str
    seed: int
    duration: float
    route: Route
    origin: tuple[float, float]
    ego: Pose
    cruise: float
    actors: tuple[Actor, ...]
    traffic: str
    delay_ticks: int

    @classmethod
    def load(
        cls, reference: str, *, seed=None, duration=None, delay=None, actor_shift=0.0, map_path=None
    ):
        p = Path(reference)
        if not p.is_file():
            p = SCENARIOS / (reference + ".json")
        data = json.loads(p.read_text())
        if data.get("version") != 1:
            raise ValueError("Expected scenario version 1")
        is_ring = data.get("map") == "ringroad"
        if map_path and not is_ring:
            raise ValueError("--map requires a ringroad scenario")
        if is_ring:
            points = lanelets(Path(map_path) if map_path else RING_ROAD)
            origin = tuple(map(float, points[0]))
            route = Route(points - np.array(origin), loop=True)
        elif data.get("map") == "polyline":
            origin = (0.0, 0.0)
            route = Route(data["centerline"])
        else:
            raise ValueError("Unknown map")
        ego = data["ego"]
        spawn = finite(ego["s"], 0, route.length)
        pose = route.pose(spawn, finite(ego.get("offset", 0), -5, 5), finite(ego["speed"], 0, 25))
        actors = []
        for a in data.get("actors", []):
            kind = a["kind"]
            if kind not in SHAPE:
                raise ValueError("Unknown actor type " + kind)
            ref = route.pose(
                finite(a["s"], 0, route.length),
                finite(a.get("offset", 0), -50, 50),
                finite(a.get("speed", 0), 0, 30),
            )
            ref = replace(
                ref, yaw=ref.yaw + math.radians(finite(a.get("heading_deg", 0), -360, 360))
            )
            start = finite(a.get("start", 0), 0, 3600)
            stop = finite(a.get("stop", 3600), start, 3600)
            if kind in ("pedestrian", "cyclist"):
                # Preserve distance travelled in timing sweeps. Changing only
                # start can strand a late cyclist in the middle of the road.
                shift = max(-start, finite(actor_shift, -60, 60))
                start += shift
                stop += shift
            body = Body(str(a["id"]), kind, ref, *SHAPE[kind])
            actors.append(make_actor(body, start, stop, a))
        if len({a.body.id for a in actors}) != len(actors):
            raise ValueError("Duplicate actor id")
        traffic = data.get("traffic", "scripted")
        if traffic not in ("scripted", "sumo"):
            raise ValueError("Unknown traffic engine")
        if traffic == "sumo" and any(
            isinstance(a, ProfileActor) or a.start or a.stop != 3600 for a in actors
        ):
            raise ValueError("Timed actions require scripted traffic")
        return cls(
            data["name"],
            int(finite(data["seed"] if seed is None else seed, 0, 2**31 - 1)),
            finite(data["duration"] if duration is None else duration, 0.1, 3600),
            route,
            origin,
            pose,
            finite(ego["cruise"], 0, 25),
            tuple(actors),
            traffic,
            int(finite(data.get("delay_ticks", 1) if delay is None else delay, 0, 600)),
        )
