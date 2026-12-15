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
"""Seeded, closed-loop traffic for a monotonic Ring Road tile.

Positions use the local reference lane X and a signed left offset in metres.
All agents decide from one snapshot before any of them moves.
"""

from __future__ import annotations

import math
import random
import re
from dataclasses import dataclass

import numpy as np

from .conditions import weather_profile
from .dynamics import TICK_HZ, limit
from .fleet import FLEET

MODELS = tuple(FLEET)
PRESETS = ("reactive", "junction", "merge", "fleet", "cycle", "dynamic")
DT = 1.0 / TICK_HZ


def _number(obj, key, default, lo, hi):
    v = obj.get(key, default)
    if type(v) not in (float, int) or not lo <= v <= hi:
        raise ValueError(f"{key} must be between {lo} and {hi}")
    return float(v)


def _fields(obj, fields):
    if not isinstance(obj, dict):
        raise ValueError("Expected an object")
    if set(obj) - set(fields.split()):
        raise ValueError(f"Unknown fields {set(obj) - set(fields.split())}")


def _seed(seed):
    if type(seed) is not int or not 0 <= seed <= 2**32 - 1:
        raise ValueError("Expected an unsigned 32-bit seed")
    return seed


def _agent(item):
    _fields(
        item,
        "id model x speed desired offset color motion delay target_offset duration spawn approach",
    )
    name, model = item.get("id"), item.get("model")
    if not isinstance(name, str) or not re.fullmatch("[A-Za-z][A-Za-z0-9_-]{0,39}", name):
        raise ValueError("Expected a short alphanumeric actor ID")
    if model not in MODELS:
        raise ValueError(f"Unknown model {model!r}")
    asset = FLEET[model]
    walk = asset["kind"] == "pedestrian"
    color = item.get("color", asset["color"])
    if not isinstance(color, str) or not re.fullmatch("#[0-9A-Fa-f]{6}", color):
        raise ValueError("Expected a six-digit hex colour")
    motion = item.get("motion", "cross" if walk else "lane")
    if motion not in ("lane", "merge", "cross") or (walk and motion != "cross"):
        raise ValueError("Expected lane, merge or cross motion. Pedestrians need cross")
    vmax = 2.5 if walk else 13.0
    speed = _number(item, "speed", 1.36 if walk else 5.0, -vmax, vmax)
    desired = _number(item, "desired", abs(speed), 0, vmax)
    offset = _number(
        item, "offset", -4 if motion == "cross" else (3.7 if speed < 0 else 0), -5, 8.5
    )
    aim = _number(
        item, "target_offset", (6.8 if offset < 0 else -4) if motion == "cross" else offset, -5, 8.5
    )
    if 0 < desired < 0.1:
        raise ValueError("Use 0 for parked actors, or at least 0.1 m/s")
    if motion == "cross" and (desired <= 0 or abs(aim - offset) < 0.5):
        raise ValueError("A crossing needs positive desired speed and a destination")
    if motion == "merge" and (desired <= 0 or abs(aim - offset) < 0.25):
        raise ValueError("A merge needs a moving vehicle and a different target offset")
    if motion == "lane" and aim != offset:
        raise ValueError("Use merge to change lanes")
    x = _number(item, "x", None, 8, 134)
    approach = _number(item, "approach", 0, -126, 126)
    if approach:
        if motion != "cross" or asset["kind"] not in ("pedestrian", "cyclist"):
            raise ValueError("Only pedestrians and cyclists crossing the road can approach")
        if abs(approach) < 2 or not 8 <= x + approach <= 134:
            raise ValueError("Use at least 2 m of approach and keep the crossing on the tile")
    return {
        **({"approach": approach} if approach else {}),
        "id": name,
        "model": model,
        "x": x,
        "offset": offset,
        "color": color,
        "motion": motion,
        "delay": _number(item, "delay", 0, 0, 360),
        "speed": speed,
        "desired": desired,
        "target_offset": aim,
        "duration": _number(item, "duration", 3.8, 2, 15),
        "spawn": _number(item, "spawn", 0, 0, 360),
    }


def validate(spec):
    """Check the complete scene before reset and return a normalized, detached copy."""
    _fields(spec, "version seed actors signal")
    if type(spec.get("version", 1)) is not int or spec.get("version", 1) != 1:
        raise ValueError("Unsupported traffic schema version")
    items = spec.get("actors")
    if not isinstance(items, list) or len(items) > 32:
        raise ValueError("Expected a list of at most 32 road users")
    actors = [_agent(a) for a in items]
    if len({a["id"] for a in actors}) != len(actors):
        raise ValueError("Duplicate actor ID")

    def dims(a):
        length, w, _ = FLEET[a["model"]]["size"]
        return (w, length) if a["motion"] == "cross" and not a.get("approach") else (length, w)

    for i, a in enumerate(actors):
        la, wa = dims(a)
        for b in actors[:i]:
            lb, wb = dims(b)
            if (
                a["spawn"] == b["spawn"]
                and abs(a["x"] - b["x"]) < (la + lb) / 2
                and abs(a["offset"] - b["offset"]) < (wa + wb) / 2
            ):
                raise ValueError(f"Overlapping spawns {a['id']} and {b['id']}")
    lights = spec.get("signal")
    if lights is not None:
        _fields(lights, "x red green yellow offset")
        lights = {
            "x": _number(lights, "x", 70, 16, 127),
            "red": _number(lights, "red", 11, 2, 120),
            "green": _number(lights, "green", 14, 2, 120),
            "yellow": _number(lights, "yellow", 3, 1, 10),
            "offset": _number(lights, "offset", 0, 0, 360),
        }
    return {"version": 1, "seed": _seed(spec.get("seed", 0)), "actors": actors, "signal": lights}


def validate_scene_file(spec):
    """Accept legacy traffic files or a scene with a complete weather profile."""
    if not isinstance(spec, dict) or spec.get("version") != 2:
        return validate(spec)
    if type(spec["version"]) is not int or spec.keys() != {"version", "traffic", "environment"}:
        raise ValueError("Expected scene version 2 with traffic and environment")
    if not isinstance(spec["environment"], dict):
        raise ValueError("Expected an environment object")
    return {
        "version": 2,
        "traffic": validate(spec["traffic"]),
        "environment": weather_profile(spec["environment"]),
    }


def preset(name, seed=0):
    """Resolve all variation up front so JSON replay never consumes randomness."""
    rng = random.Random(_seed(seed))

    def vary(value, spread=0.25):
        return round(value + rng.uniform(-spread, spread), 3)

    def user(model, x, speed, **options):
        return dict(id=options.pop("id", model), model=model, x=x, speed=speed, **options)

    signal = None
    if name == "reactive":
        actors = [
            user("sedan", 57, vary(6.5), id="lead"),
            user("truck", 121, vary(-8), id="oncoming"),
            user("commuter", 70, vary(1.4, 0.08), id="walker", delay=vary(2.85, 0.1)),
        ]
    elif name == "junction":
        actors = [
            user("bus", 126, vary(-6.7)),
            user("pedestrian", 70, vary(1.44, 0.07), delay=1.5),
            user("cyclist", 73, 3.2, motion="cross", offset=7, target_offset=-4, delay=vary(4.5)),
        ]
        signal = {"x": 70, "red": vary(11.5), "green": 16, "yellow": 3}
    elif name == "dynamic":
        # The first car is already through the junction. The two arriving
        # vehicles queue and resume independently as the crossing clears.
        actors = [
            user("suv", 55, vary(-8.5)),
            user("sedan", 116, vary(-7.3), color="#A64538"),
            user("van", 133, vary(-8.4)),
            user("commuter", 66, vary(1.52, 0.04), offset=-4.5, target_offset=7, approach=4),
            user(
                "cyclist",
                83,
                vary(3.5, 0.08),
                motion="cross",
                offset=7.8,
                target_offset=-4.5,
                approach=-11,
                delay=5,
            ),
        ]
        signal = {"x": 70, "red": vary(14.5), "green": 19, "yellow": 3}
    elif name == "merge":
        # Two lanes temporarily flow in the same direction for this manoeuvre.
        actors = [
            user(
                "van",
                46,
                vary(5.2),
                motion="merge",
                delay=vary(1.85, 0.15),
                offset=3.7,
                target_offset=0,
            ),
            user("suv", 88, vary(3.5), offset=3.7),
        ]
    elif name == "fleet":
        actors = [
            user("sedan", 47, vary(5.5)),
            user("van", 70, vary(3.6)),
            user("bus", 92, vary(-6.2)),
            user("truck", 129, vary(-9.5)),
        ]
    elif name == "cycle":
        actors = [
            user("cyclist", 70, vary(3.4), motion="cross", delay=vary(4.6, 0.15)),
            user("van", 119, vary(-6.5)),
        ]
    else:
        raise ValueError(f"Unknown reactive preset {name!r}")
    return validate({"actors": actors, "seed": seed, "signal": signal})


class _Road:
    """Cheap scalar lane and terrain queries for many-agent rollouts."""

    def __init__(self, lane, terrain):
        self.first, self.last = lane.start, lane.end
        axis = np.linspace(self.first, self.last, 1 + math.ceil((self.last - self.first) * 10))
        self.density = (len(axis) - 1) / (self.last - self.first)
        self.y = lane.spline(axis).tolist()
        self.angle = np.arctan(lane.spline(axis, 1)).tolist()
        self.curve = np.gradient(self.angle, axis).tolist()
        self.terrain = terrain

    def lane(self, x):
        u = limit((x - self.first) * self.density, 0, len(self.y) - 1)
        i = min(int(u), len(self.y) - 2)
        w = u - i
        return tuple(a[i] + w * (a[i + 1] - a[i]) for a in (self.y, self.angle, self.curve))

    def height(self, x, y):
        # Same diagonal and interpolation as Terrain.height, without per-actor array allocations.
        terrain = self.terrain
        if not hasattr(terrain, "z"):
            return float(terrain.height(x, y))
        grid = terrain.z
        u = (x - float(terrain.origin[0])) / terrain.spacing
        v = (y - float(terrain.origin[1])) / terrain.spacing
        if not (0 <= u <= grid.shape[0] - 1 and 0 <= v <= grid.shape[1] - 1):
            raise ValueError("Traffic outside the terrain grid")
        i, j = min(int(u), grid.shape[0] - 2), min(int(v), grid.shape[1] - 2)
        u, v = u - i, v - j
        k = int(u + v > 1)
        upper = max(u + v - 1, 0)
        return (
            abs(1 - u - v) * float(grid[i + k, j + k])
            + (u - upper) * float(grid[i + 1, j])
            + (v - upper) * float(grid[i, j + 1])
        )

    def project(self, x, d):
        y, heading, _ = self.lane(x)
        xx = x - d * math.sin(heading)
        yy = y + d * math.cos(heading)
        return xx, yy, self.height(xx, yy), heading


class _Approach:
    """Sidewalk tangent, quarter-circle turn and straight crossing in lane coordinates."""

    accel = 2.4  # m/s² for both launch and braking

    def __init__(self, spec):
        dx = spec["approach"]
        dy = spec["target_offset"] - spec["offset"]
        self.forward = math.copysign(1, dx)
        self.across = math.copysign(1, dy)
        self.x = spec["x"] + dx
        self.y = spec["offset"]
        self.radius = min(1.75 if spec["model"] == "cyclist" else 0.65, abs(dy) / 2)
        self.corner = abs(dx) - self.radius
        self.arc = math.pi * self.radius / 2
        self.length = self.corner + self.arc + abs(dy) - self.radius
        self.turn_speed = min(spec["desired"], math.sqrt(2.2 * self.radius))
        # Extra time compared to a straight crossing at cruise speed.
        self.turn_delay = self.arc / self.turn_speed - self.radius / spec["desired"]

    def pose(self, distance):
        s = distance - self.corner
        angle = limit(s / self.radius, 0, math.pi / 2)
        x = self.x + self.forward * (min(0, s) + self.radius * (math.sin(angle) - 1))
        y = self.y + self.across * (max(0, s - self.arc) + self.radius * (1 - math.cos(angle)))
        yaw = math.atan2(self.across * math.sin(angle), self.forward * math.cos(angle))
        return x, y, yaw


@dataclass
class _Agent:
    spec: dict
    accel: float = 0.0
    steer: float = 0.0
    phase: float = 0.0
    distance: float = 0.0
    pitch: float = 0.0
    roll: float = 0.0
    heave: float = 0.0
    progress: float = 0.0
    lateral: float = 0.0
    began: float | None = None
    behavior: str = "cruise"

    def __post_init__(self):
        spec = self.spec
        self.asset = FLEET[spec["model"]]
        self.length, self.width, self.height = self.asset["size"]
        self.x = spec["x"]
        self.d = spec["offset"]
        self.aim = spec["target_offset"]
        self.desired = spec["desired"]
        self.cross = spec["motion"] == "cross"
        self.merge = spec["motion"] == "merge"
        self.v = 0.0 if self.cross else abs(spec["speed"])
        if self.cross:
            self.direction = 1 if self.aim > self.d else -1
            self.behavior = "waiting"
        else:
            self.direction = 1 if spec["speed"] >= 0 else -1
        self.approach = _Approach(spec) if "approach" in spec else None
        if self.approach:
            self.behavior = "approaching"
        self.heavy = spec["model"] in ("truck", "bus")

    def footprint(self):
        # Local oriented dimensions expressed on the two road-aligned axes.
        if self.approach:
            _, _, yaw = self.approach.pose(self.distance)
            c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
            length = c * self.length + s * self.width
            width = s * self.length + c * self.width
            return self, self.x, self.d, self.v * math.cos(yaw), length, width
        if self.cross:
            return self, self.x, self.d, 0.0, self.width, self.length
        return self, self.x, self.d, self.direction * self.v, self.length, self.width

    def _shares_crossing(self, other, t):
        """Reserve intersecting paths until the first user clears them."""
        if not (self.approach or other.approach):
            return False
        here = self.approach.x if self.approach else self.x
        there = other.approach.x if other.approach else other.x
        if abs(here - there) > (self.width + other.width) / 2 + 0.25:
            return False
        if max(self.d, self.aim) + (self.length + other.length) / 2 < min(other.d, other.aim):
            return False
        if max(other.d, other.aim) + (self.length + other.length) / 2 < min(self.d, self.aim):
            return False
        if other.began is not None and other.began < t:
            return True
        # Simultaneous requests use stable IDs, independent of actor list order.
        ready = not other.approach or other.distance >= other.approach.corner
        return ready and t >= other.spec["delay"] and other.spec["id"] < self.spec["id"]

    def _gap_clear(self, t, traffic, signal):
        # Look for a safe gap before leaving the kerb. Vehicles far enough
        # away to brake can yield. Vehicles already committed pass first.
        target = self.approach.x if self.approach else self.x
        if signal and abs(target - signal["cross_x"]) <= 5:
            duration = abs(self.aim - self.d) / self.desired
            if self.approach:
                # Allow for the turn, launch and braking at the far side.
                duration += self.approach.turn_delay + self.desired / self.approach.accel + 0.35
            else:
                duration += 0.8
            if not signal["walk"] or signal["remaining"] < duration:
                return False
        for a, x, d, v, length, width in traffic:
            if a is self:
                continue
            if a is not None and a.cross:
                if self._shares_crossing(a, t):
                    return False
                continue
            if not min(self.d, self.aim) - width * 0.5 <= d <= max(self.d, self.aim) + width * 0.5:
                continue
            sign = 1 if v >= 0 else -1
            approach = sign * (target - x)
            gap = approach - (length + self.width) * 0.5
            if abs(x - target) < (length + self.width) * 0.5 + 0.5:
                return False
            if approach < 0 or abs(v) < 0.1:
                continue
            if gap < 2.3 + 0.45 * abs(v) + v * v / 7.5:
                return False
            # For EVE the pedestrian must enter actual laser coverage in
            # time. Avoid stepping in front of a fast approaching ego car.
            if a is None:
                before = max(0, abs(d - self.d) - width * 0.5 - self.length * 0.5)
                visible_in = before / self.desired + 0.27
                if self.approach:
                    visible_in += self.approach.turn_delay + self.desired / (
                        2 * self.approach.accel
                    )
                if gap < abs(v) * visible_in + v * v / 10 + 1.1:
                    return False
        return True

    def _merge_clear(self, traffic):
        # Check both the front and rear gap throughout the manoeuvre.
        sign = self.direction
        for a, x, d, v, length, w in traffic:
            if a is self or abs(d - self.aim) > (w + self.width) * 0.5 + 0.45:
                continue
            now = sign * (x - self.x)
            future = now + (sign * v - self.v) * self.spec["duration"]
            space = (length + self.length) * 0.5 + 2 + max(self.v, abs(v)) * 0.85
            if min(abs(now), abs(future)) < space or now * future <= 0:
                return False
        return True

    def _approach_demand(self, t, traffic, signal):
        """Brake before turning, then accept a gap using the current road state."""
        route = self.approach
        if self.distance >= route.length:
            return 0.0
        remaining = route.corner - self.distance
        speed = self.desired
        if remaining > 0:
            self.behavior = "approaching"
            # Keep room behind other sidewalk users, including those still waiting.
            for other, x, d, _, length, width in traffic:
                if other is self or abs(d - self.d) > (width + self.width) / 2 + 0.15:
                    continue
                ahead = route.forward * (x - self.x)
                gap = ahead - (length + self.length) / 2 - 0.45
                if ahead > 0 and gap < remaining:
                    remaining = max(0, gap)
                    self.behavior = "yield"
        else:
            if self.began is None:
                self.behavior = "waiting"
                if t < self.spec["delay"] or not self._gap_clear(t, traffic, signal):
                    return 0.0
                self.began = t
            self.behavior = "crossing"
            remaining = route.length - self.distance
            if self.distance < route.corner + route.arc:
                # Limit lateral acceleration through the bend.
                speed = route.turn_speed
        # With trapezoidal integration reserve one tick of travel before
        # braking at 2.4 m/s². This avoids a last-step velocity discontinuity.
        a = route.accel
        half = a * DT / 2
        safe = math.sqrt(max(0, 2 * a * remaining - 2 * half * self.v + half**2)) - half
        return limit((min(speed, max(0, safe)) - self.v) / DT, -a, a)

    def decide(self, t, traffic, signal):
        if self.approach:
            return self._approach_demand(t, traffic, signal)
        if self.cross:
            if self.d == self.aim:
                self.behavior = "arrived"
                return 0.0
            if self.began is None:
                if t < self.spec["delay"] or not self._gap_clear(t, traffic, signal):
                    return 0.0
                self.began = t
            self.behavior = "crossing"
            a = 2.4 if self.asset["kind"] == "pedestrian" else 3.0
            speed = min(self.desired, math.sqrt(2 * a * abs(self.aim - self.d)))
            return limit((speed - self.v) / DT, -a, a)
        if self.merge and self.began is None and t >= self.spec["delay"] and self.v > 2.0:
            if self._merge_clear(traffic):
                self.began = t
        self.behavior = (
            "merge" if self.merge and self.began is not None and self.d != self.aim else "cruise"
        )
        if self.desired == 0:
            self.behavior = "parked" if self.v == 0 else "braking"
            return -3.5
        # Intelligent Driver Model with separate free and interaction terms.
        accel = 1.25 if self.heavy else 2.0
        braking = 2.35 if self.heavy else 3.0
        v = self.v
        free = accel * (1 - (v / self.desired) ** 4)
        demand = free
        if signal and signal["phase"] != "green":
            line = signal["cross_x"] - self.direction * 3.5
            remaining = self.direction * (line - self.x) - self.length * 0.5
            if remaining >= 0 and (signal["phase"] == "red" or remaining > v * v / 8 + 0.5):
                if remaining < max(2.6, v * v / (2 * braking) + v * 0.35 + 1.6):
                    self.behavior = "red light"
                    demand = min(
                        demand,
                        -v * v / (2 * max(0.05, remaining - 1.25)) if remaining > 1.4 else -3.0,
                    )
        for a, x, d, speed, length, width in traffic:
            if a is self:
                continue
            gap = self.direction * (x - self.x)
            if gap <= 0:
                continue
            margin = (width + self.width) * 0.5 + 0.22
            if a is not None and a.cross:
                if a.began is None or a.began >= t or a.d == a.aim:
                    continue
                if not min(d, a.aim) - margin < self.d < max(d, a.aim) + margin:
                    continue
            elif abs(d - self.d) > margin:
                continue
            gap = max(0.1, gap - (self.length + length) * 0.5)
            advantage = v - speed * self.direction
            desired_gap = 2.3 + max(
                0.0, v * 1.25 + v * advantage / (2 * math.sqrt(accel * braking))
            )
            need = free - accel * (desired_gap / gap) ** 2
            if abs(speed) < 0.05 and gap < 2.7 and v < 0.45:
                need = -2.0
            if need < demand:
                demand = need
                if gap < desired_gap * 2:
                    self.behavior = "yield" if a is not None and a.cross else "follow"
        return limit(demand, -6.0, accel)

    def step(self, demand, t, road):
        old = self.v
        if self.cross:
            self.accel = demand
        else:
            max_step = DT * (6 if self.heavy else 11)
            self.accel += limit(demand - self.accel, -max_step, max_step)
        self.v = max(0.0, old + self.accel * DT)
        if self.v == 0 and self.accel < 0:
            self.accel = 0.0
        distance = (old + self.v) * 0.5 * DT
        if self.approach:
            route = self.approach
            stop = route.corner if self.began is None else route.length
            if self.distance + distance >= stop - 1e-7:
                distance = stop - self.distance
                self.v = self.accel = 0.0
                self.behavior = "waiting" if self.began is None else "arrived"
            self.x, self.d, _ = route.pose(self.distance + distance)
            if self.asset["kind"] == "cyclist":
                steer = 0.0
                if self.began is not None and self.distance < route.corner + route.arc:
                    curvature = route.forward * route.across / route.radius
                    steer = limit(math.atan(curvature * self.asset["wheelbase"]), -0.54, 0.54)
                self.steer += limit(steer - self.steer, -1.8 * DT, 1.8 * DT)
            if self.behavior == "arrived":
                self.d = self.aim
        elif self.cross:
            distance = min(distance, abs(self.aim - self.d))
            self.d += self.direction * distance
            if abs(self.aim - self.d) < 1.0e-7:
                self.d = self.aim
                self.accel = self.v = 0.0
                self.behavior = "arrived"
        else:
            # A quintic transition reaches both lane centres with zero lateral
            # velocity and acceleration. Keep lateral demand tied to progress.
            start = self.d
            if self.merge and self.began is not None:
                # Bound the maximum lateral step of the quintic by travelled
                # distance, including for a merge interrupted by braking.
                width = abs(self.aim - self.spec["offset"])
                self.progress += min(DT / self.spec["duration"], 0.65 * distance / (1.875 * width))
                u = min(self.progress, 1.0)
                ease = u**3 * (10 + u * (-15 + 6 * u))
                self.d = (
                    self.aim
                    if u >= 1
                    else self.spec["offset"] + (self.aim - self.spec["offset"]) * ease
                )
            lateral = (self.d - start) / DT
            _, heading, curvature = road.lane(self.x)
            advance = math.sqrt(max(0.0, distance * distance - (self.d - start) ** 2))
            self.x += (
                self.direction
                * advance
                * math.cos(heading)
                / max(0.75, 1 - self.d * curvature * math.cos(heading))
            )
            side_accel = self.direction * (
                (lateral - self.lateral) / DT + curvature * self.v * self.v
            )
            self.lateral = lateral
            # Pure kinematic steering and damped visual chassis travel. No
            # suspension displacement is used to change the sensor proxy.
            aim = math.atan2(side_accel * self.asset["wheelbase"], max(self.v * self.v, 2.0))
            self.steer += limit(aim - self.steer, -0.9 * DT, 0.9 * DT)
            self.steer = limit(self.steer, -0.54, 0.54)
            self.pitch += DT * 8 * (self.accel * 0.004 - self.pitch)
            self.roll += DT * 7 * (limit(side_accel * 0.007, -0.045, 0.045) - self.roll)
            self.heave += DT * 10 * (-abs(self.accel) * 0.0015 - self.heave)
        self.distance += distance
        radius = self.asset["radius"]
        self.phase = (self.distance / (radius if radius else 1.36 / math.tau)) % math.tau

    def snapshot(self, road):
        x, y, z, heading = road.project(self.x, self.d)
        if self.approach:
            _, _, turn = self.approach.pose(self.distance)
            yaw = heading + turn
        elif self.cross:
            yaw = heading + self.direction * math.pi / 2
        else:
            yaw = heading + (math.pi if self.direction < 0 else 0)
            if self.v > 0.01:
                yaw += math.asin(limit(self.direction * self.lateral / self.v, -1, 1))
        yaw = math.remainder(yaw, math.tau)
        return {
            "id": self.spec["id"],
            "kind": self.asset["kind"],
            "model": self.spec["model"],
            "x": x,
            "y": y,
            "z": z,
            "yaw": yaw,
            "vx": self.v * math.cos(yaw),
            "vy": self.v * math.sin(yaw),
            "length": self.length,
            "width": self.width,
            "height": self.height,
            "phase": self.phase,
            "color": self.spec["color"],
            "steer": self.steer,
            "brake": bool(
                self.accel < -0.4
                or (self.v < 0.08 and self.behavior in ("red light", "follow", "yield"))
            ),
            "accel": self.accel,
            "pitch": self.pitch,
            "roll": self.roll,
            "heave": self.heave,
            "cadence": (self.distance * math.tau / 4.2) % math.tau,
            "behavior": self.behavior,
        }


class ReactiveTraffic:
    """Deterministic road users. Feed one ego pose per physics tick for feedback.

    A larger jump holds the given ego pose for each substep. Rewind starts
    a fresh rollout, so reconstruct feedback by replaying the ego inputs.
    """

    def __init__(self, lane, terrain, spec):
        self.spec = validate(spec)
        self.road = _Road(lane, terrain)
        self.light = self.spec["signal"]
        self.fixture = None
        if self.light:
            centre = self.light["x"]
            x, y, z, heading = self.road.project(centre - 3.5, -2.55)
            sx, sy, sz, _ = self.road.project(centre - 3.5, 0)
            self.fixture = {
                "x": x,
                "y": y,
                "z": z,
                "yaw": math.remainder(heading + math.pi, math.tau),
                "stop_x": sx,
                "stop_y": sy,
                "stop_z": sz,
                "cross_x": centre,
            }
        self.reset()

    def reset(self):
        self.tick = 0
        self.agents = [_Agent(a) for a in self.spec["actors"] if a["spawn"] == 0]
        self.pending = [_Agent(a) for a in self.spec["actors"] if a["spawn"] > 0]
        self.signal = self._light(0.0)
        self.hold = self.committed = False

    def _spawn(self, observer):
        # Defer a timed spawn if an earlier entrant or EVE is in its footprint.
        traffic = [a.footprint() for a in self.agents]
        if observer is not None:
            traffic.append(observer)
        for a in self.pending.copy():
            if self.tick / TICK_HZ < a.spec["spawn"]:
                continue
            item = a.footprint()
            if any(
                abs(x - a.x) < (length + item[4]) / 2 + 2 + abs(speed - item[3]) * 0.6
                and abs(d - a.d) < (width + item[5]) / 2 + 0.15
                for _, x, d, speed, length, width in traffic
            ):
                continue
            traffic.append(item)
            self.agents.append(a)
            self.pending.remove(a)

    def _light(self, t):
        if not self.light:
            return None
        light = self.light
        total = light["red"] + light["green"] + light["yellow"]
        when = (t + light["offset"]) % total
        for phase in ("red", "green", "yellow"):
            if when < light[phase]:
                break
            when -= light[phase]
        remaining = light[phase] - when
        walk = phase == "red" and remaining > 1.0 and when >= 0.6
        return dict(self.fixture, phase=phase, remaining=remaining, walk=walk)

    def obey_signal(self, ego, target, reason):
        """Optional signal phase and timing input to the local controller."""
        if not self.signal or self.signal["phase"] == "green":
            self.hold = self.committed = False
            return target, reason
        gap = self.signal["stop_x"] - ego.x - 2.06
        if gap < 0 or self.committed:
            return target, reason
        v = ego.speed
        braking = v * v / 12 + 0.16 * v
        if self.signal["phase"] == "yellow" and gap < braking and not self.hold:
            self.committed = True
            return target, reason
        if gap <= braking + 1.6 or (v < 0.1 and gap < 7.0):
            self.hold = True
        if self.hold:
            return 0.0, "red light"
        return target, reason

    def at(self, seconds, ego=None):
        if not 0 <= seconds <= 360:
            raise ValueError("Traffic clock outside 0 to 360 seconds")
        tick = round(seconds * TICK_HZ)
        if tick < self.tick:
            self.reset()
        observer = None
        if ego is not None:
            y, heading, _ = self.road.lane(ego.x)
            d = (ego.y - y) * math.cos(heading)
            observer = (None, ego.x, d, ego.speed * math.cos(ego.yaw - heading), 4.12, 1.82)
        while self.tick < tick:
            t = self.tick / TICK_HZ
            traffic = [a.footprint() for a in self.agents]
            if observer is not None:
                traffic.append(observer)
            actions = [a.decide(t, traffic, self.signal) for a in self.agents]
            for a, demand in zip(self.agents, actions, strict=True):
                a.step(demand, t, self.road)
            self.agents = [a for a in self.agents if self.road.first <= a.x <= self.road.last]
            self.tick += 1
            self.signal = self._light(self.tick / TICK_HZ)
            if self.pending:
                self._spawn(observer)
        return [a.snapshot(self.road) for a in self.agents]
