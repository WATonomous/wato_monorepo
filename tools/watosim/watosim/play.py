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
"""Local, tick-driven Ring Road session. No ROS sockets or remote assets."""

from __future__ import annotations

import hashlib
import json
import math
from copy import copy

import numpy as np


def snapshot(sim, lidar=False):
    state = sim.state()
    if lidar:
        pts = sim.last_scan.points
        h = sim.scan_heights
        mask = (pts[:, 0] > -7) & (pts[:, 0] < 31) & (abs(pts[:, 1]) < 15) & np.isfinite(h)
        # One compact packet per scan. Coordinates in decimetres.
        view = np.column_stack([pts[mask, :2] * 10, h[mask] * 10])
        state["cloud"] = np.rint(view[:: max(1, len(view) // 2200)]).astype(int).ravel().tolist()
    return state


def _trace_row(sim):
    row = sim.state()
    if sim.tick % sim.scan_period == 0:
        row["scan_sha256"] = hashlib.sha256(sim.last_scan.points.tobytes()).hexdigest()
    return json.dumps(row, allow_nan=False, separators=(",", ":")).encode() + b"\n"


def step(sim, packet, trace=None, notify=None):
    count = packet.get("ticks", 0)
    if type(count) is not int or not 0 <= count <= 10:
        raise ValueError("Expected 0 to 10 ticks")
    args = {k: float(packet.get(k, 0.0)) for k in ("steer", "throttle", "brake")}
    mode = packet.get("mode", "auto")
    if mode not in ("manual", "auto") or not all(map(math.isfinite, args.values())):
        raise ValueError("Invalid driver command")
    if packet.get("reset"):
        from .tile_traffic import MODES

        traffic = packet.get("scene", packet.get("traffic", sim.traffic_source))
        if traffic == "custom" and isinstance(sim.traffic_source, dict):
            traffic = sim.traffic_source
        if not isinstance(traffic, dict) and traffic not in MODES:
            raise ValueError("Unknown scene")
        from .conditions import sensors, weather_profile
        from .reactive import validate

        if isinstance(traffic, dict):
            traffic = validate(traffic)
        conditions = weather_profile(packet.get("environment", sim.weather_profile))
        instruments = sensors(packet.get("sensors", sim.sensors))
        use_mesh = packet.get("mesh_lidar", sim.lidar.mesh_actors)
        if type(use_mesh) is not bool:
            raise ValueError("Expected a boolean for mesh_lidar")
        # Reset replaces the per-run state. Share the static tile geometry, but
        # keep all changes private until the new scene's first scan succeeds.
        candidate = copy(sim)
        candidate.weather_profile = conditions
        candidate.sensors = instruments
        candidate.lidar = copy(sim.lidar)
        candidate.lidar.mesh_actors = use_mesh
        candidate.reset(traffic=traffic)
        vars(sim).update(vars(candidate))
        if trace is not None:
            trace.clear()
    for _ in range(count):
        if sim.finished:
            break
        sim.control(mode, **args)
        if trace is not None:
            tick = sim.tick
            row = _trace_row(sim)
        sim.advance()
        if sim.tick >= 360 * 60 and not sim.finished:
            sim.finished = "timeout"
        if trace is not None:
            # A coverage failure can stop the vehicle without advancing the clock.
            if sim.tick != tick:
                trace.append(row)
            if sim.finished:
                trace.append(_trace_row(sim))
        if notify:
            notify()
    return snapshot(
        sim, packet.get("cloud") and packet.get("last", -1) != sim.tick // sim.scan_period
    )
