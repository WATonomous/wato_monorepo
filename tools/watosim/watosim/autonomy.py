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
"""Sensor-only baseline, with future swept-footprint queries and predictive steering."""

import math

import numpy as np

from .dynamics import MAX_STEER, WHEELBASE, limit
from .perception import LocalWorld
from .route import Route
from .types import Command, Plan, Pose


def _steering_route(route: Route) -> Route:
    """Fit minimum-radius arcs at abrupt polyline corners, in route order.

    A hairpin with nearly parallel legs needs extra lateral space on both
    sides. Share this offset, and ease back to the unmodified centreline.
    """
    units = route.unit
    angle = np.diff(np.unwrap(np.arctan2(units[:, 1], units[:, 0])))
    turn = np.flatnonzero(abs(angle) > math.radians(75)) + 1
    if not len(turn):
        return route
    radius = WHEELBASE / math.tan(MAX_STEER)
    output = []
    cursor = 0
    transition = 9.0
    for i in turn:
        if route.s[i] < cursor:
            continue
        j = i
        theta = angle[i - 1]
        # Combine a short intermediate segment and a second same-direction
        # turn when they form one U-turn.
        if (
            i < len(angle)
            and route.lengths[i] < 3 * radius
            and theta * angle[i] > 0
            and abs(abs(theta + angle[i]) - math.pi) < 0.24
        ):
            j = i + 1
            theta += angle[i]
        sign = math.copysign(1.0, theta)
        u, v = units[i - 1], units[j]
        n = sign * np.array([-u[1], u[0]])
        m = sign * np.array([-v[1], v[0]])
        a, b = route.xy[i], route.xy[j]
        if i != j:
            # Equal distance from incoming and outgoing lines.
            c = b - u * (radius * 0.25)
            c += (n - m) * (((c - b) @ m - (c - a) @ n) / np.dot(n - m, n - m))
        else:
            h = math.cos(theta / 2)
            if h < 0.05:
                continue
            # Balance the inside cut against the outward offset on each leg.
            c = a + (n + m) * radius / (h * (1 + h))
        start = route.s[i] + (c - a) @ u
        end = route.s[j] + (c - b) @ v
        if start < route.s[i - 1] or end > route.s[j + 1] or start >= end:
            continue
        if start - transition < cursor or end + transition > route.length:
            continue
        output.extend(route.xy[(route.s >= cursor) & (route.s < start - transition)])
        # Smoothly approach the outer edge of the turn.
        blend = np.linspace(0.0, 1.0, 36, endpoint=False)
        ease = blend**2 * (3 - 2 * blend)
        approach = route.sample(start - transition + blend * transition)
        output.extend(approach + ease[:, None] * (c - radius * n - route.sample(start)))
        arc = np.linspace(0.0, theta, math.ceil(abs(theta) * radius / 0.2), endpoint=False)
        output.extend(c - radius * (np.cos(arc)[:, None] * n - np.sin(arc)[:, None] * sign * u))
        departure = route.sample(end + blend * transition)
        output.extend(departure + (1 - ease)[:, None] * (c - radius * m - route.sample(end)))
        cursor = end + transition
    output.extend(route.xy[route.s >= cursor])
    return Route(output, route.loop) if cursor else route


class Planner:
    def __init__(self, route: Route, speed_limit: float, *, cautious=False):
        self.cautious = cautious
        self.route = _steering_route(route)
        self.speed_limit = speed_limit
        self.hold_until = -1.0

    @staticmethod
    def _visibility_limit(coords, model):
        # Probe both roadsides, 4.5 m off the sampled path. A foreground
        # surface can hide a crossing actor before any track is available.
        delta = np.diff(coords, axis=0)
        normals = np.column_stack((-delta[:, 1], delta[:, 0]))
        normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-6)
        sides = np.array([-4.5, 4.5])[None, :, None]
        probes = coords[:-1, None, :] + sides * normals[:, None, :]
        mask = model.occluded(probes.reshape(-1, 2)).reshape(-1, 2)
        blocked = np.flatnonzero(mask.any(axis=1))
        if not len(blocked):
            return math.inf
        # Target 4 m/s five metres before the blind section. Approach at a
        # nominal 2 m/s² deceleration. This heuristic has no actor labels.
        approach = max(0.0, float(blocked[0]) * 0.5 - 5.0)
        return math.sqrt(4.0**2 + 2 * 2.0 * approach)

    def plan(self, p: Pose, model: LocalWorld, t: float):
        s, _ = self.route.project(p.x, p.y)
        coords = self.route.sample(s + np.arange(0.0, 32.5, 0.5))
        path = tuple(map(tuple, coords.tolist()))
        if model.last is None and t < 0.1:
            return Plan(path, min(p.speed, self.speed_limit), "initialising")
        if model.last is None or t - model.last > 0.3:
            return Plan(path, 0.0, "no_fresh_scan")
        # Cap cruise before sharp bends and stop at the end of open roads.
        bends = np.diff(np.unwrap(np.arctan2(*np.diff(coords, axis=0).T[::-1])))
        # Average over 3 m (six 0.5 m intervals) to avoid spurious spikes
        # at polyline vertices, even on gentle curves. Retain a 2 m bound
        # for isolated corners whose neighbours turn in the opposite direction.
        isolated = float(np.max(np.abs(bends[:25]))) / 2
        sustained = float(np.max(np.abs(np.convolve(bends[:25], np.ones(6), "valid")))) / 3
        curvature = max(isolated, sustained)
        limit_v = min(self.speed_limit, math.sqrt(2.25 / max(0.001, curvature)))
        if not self.route.loop:
            limit_v = min(limit_v, math.sqrt(max(0.0, 5 * (self.route.length - s - 2.5))))
        reason = "cruise" if limit_v >= self.speed_limit - 0.01 else "route_limit"
        # Estimate first conflict along the lane. Sample stationary footprint too
        # so a stopped vehicle can restart after a crossing obstacle clears.
        if model.objects:
            stopping = 4.7 + p.speed * 0.57 + p.speed**2 / 9.0
            for dt in np.arange(0.0, 2.51, 0.15):
                advance = p.speed * dt
                if advance > stopping:
                    break
                center = self.route.pose(s + advance)
                c, sn = math.cos(center.yaw), math.sin(center.yaw)
                cloud = model.points(t + float(dt))
                x, y = (cloud - [center.x, center.y]).T
                along = x * c + y * sn
                left = y * c - x * sn
                overlap = (np.abs(left) < 1.18) & (along >= -1.9) & (along < 3.4)
                if overlap.any():
                    self.hold_until = t + 0.28
                    break
        if self.hold_until > t:
            return Plan(path, 0.0, "yield")
        if self.cautious and limit_v > 4.0:
            cap = self._visibility_limit(coords, model)
            if cap < limit_v:
                return Plan(path, cap, "limited_visibility")
        return Plan(path, limit_v, reason)


def control(p: Pose, plan: Plan, last: Command) -> Command:
    """Evaluate 19 constant steering inputs on a 1 s kinematic rollout.

    Select one input and solve again next control period. The speed setpoint
    is chosen by the planner and tracked by the actuator.
    """
    v = max(2.8, p.speed)
    coords = np.asarray(plan.path)
    d = np.arange(len(coords)) * 0.5
    t = np.arange(0.1, 1.01, 0.1)
    reference = np.column_stack([np.interp(t * v, d, axis) for axis in coords.T])
    candidates = np.clip(last.steer + np.linspace(-0.18, 0.18, 19), -MAX_STEER, MAX_STEER)
    omega = (v / WHEELBASE * np.tan(candidates))[:, None]
    angle = p.yaw + omega * (t - 0.05)
    xs = p.x + np.cumsum(np.cos(angle) * v * 0.1, axis=1)
    ys = p.y + np.cumsum(np.sin(angle) * v * 0.1, axis=1)
    cost = np.sum(((xs - reference[:, 0]) ** 2 + (ys - reference[:, 1]) ** 2) * t, axis=1)
    cost += 0.28 * (candidates - last.steer) ** 2 + 0.04 * candidates**2
    steer = float(candidates[np.argmin(cost)])
    return Command(limit(plan.target_speed, 0.0, 25.0), steer)
