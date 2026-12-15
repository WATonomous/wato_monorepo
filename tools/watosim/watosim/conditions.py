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
"""Repeatable sensor timing and sensitivity controls for a Ring Road experiment."""

import math

import numpy as np

from .dynamics import TICK_HZ
from .types import Scan


def settings(value, fields):
    if value is None:
        value = {}
    if not isinstance(value, dict) or value.keys() - fields.keys():
        raise ValueError("Unexpected setting")
    result = {}
    for name, (default, lo, hi) in fields.items():
        x = value.get(name, default)
        if type(x) not in (int, float) or not math.isfinite(x) or not lo <= x <= hi:
            raise ValueError(f"Expected {name} in [{lo}, {hi}]")
        result[name] = x
    return result


WEATHER_FIELDS = {
    "rain": (0.0, 0.0, 1.0),
    "visibility": (2000.0, 20.0, 2000.0),
    "exposure": (0.0, -2.0, 2.0),
    "twilight": (0.0, 0.0, 1.0),
}


def weather(value=None):
    """Normalize a snapshot. Preserve the three-field layout of existing traces."""
    result = settings(value, WEATHER_FIELDS)
    if not value or "twilight" not in value:
        del result["twilight"]
    return {k: float(v) for k, v in result.items()}


def weather_profile(value=None):
    """Validate the starting conditions and an optional single timed transition."""
    if value is None:
        return weather()
    if not isinstance(value, dict):
        raise ValueError("Expected an environment object")
    initial = value.copy()
    target = initial.pop("transition", None)
    start = weather(initial)
    if target is None:
        return start
    if not isinstance(target, dict) or not {"start_s", "duration_s"} <= target.keys():
        raise ValueError("A transition needs start_s and duration_s")
    timing = settings(
        {k: target[k] for k in ("start_s", "duration_s")},
        {"start_s": (0.0, 0.0, 359.0), "duration_s": (1.0, 0.1, 360.0)},
    )
    if timing["start_s"] + timing["duration_s"] > 360:
        raise ValueError("Weather transition ends after 360 seconds")
    start.setdefault("twilight", 0.0)
    end = weather({**start, **{k: v for k, v in target.items() if k not in timing}})
    return {**start, "transition": {**timing, **end}}


def weather_at(profile, tick):
    """Evaluate normalized conditions at a physics tick, independent of render FPS."""
    end = profile.get("transition")
    if end is None:
        return profile.copy()
    elapsed = tick / TICK_HZ - end["start_s"]
    if elapsed <= 0:
        return {k: profile[k] for k in WEATHER_FIELDS}
    if elapsed >= end["duration_s"]:
        return {k: end[k] for k in WEATHER_FIELDS}
    u = elapsed / end["duration_s"]
    weight = u * u * (3 - 2 * u)
    result = {}
    for k in WEATHER_FIELDS:
        a, b = profile[k], end[k]
        if a == b:
            result[k] = a
        elif k == "visibility":
            # Both the fog shader and LiDAR attenuation depend on optical density.
            result[k] = 1 / ((1 - weight) / a + weight / b)
        else:
            result[k] = (1 - weight) * a + weight * b
    return result


def _transition(start_s, duration_s, **target):
    return weather_profile({"transition": {"start_s": start_s, "duration_s": duration_s, **target}})


WEATHER_PRESETS = {
    "clear": weather({"twilight": 0.0}),
    "dusk": _transition(1, 11, rain=0.6, visibility=145, twilight=0.82),
    "shower": _transition(2, 6, rain=0.9, visibility=110, exposure=-0.2),
    "fog": _transition(1, 9, visibility=38),
}


def sensors(value=None):
    data = settings(
        value,
        {
            "lidar_hz": (10, 5, 20),
            "camera_hz": (10, 5, 20),
            "range_m": (65.0, 5.0, 65.0),
            "dropout": (0.0, 0.0, 1.0),
        },
    )
    for k in ("lidar_hz", "camera_hz"):
        if data[k] not in (5, 10, 15, 20):
            raise ValueError("Supported sensor rates are 5, 10, 15 and 20 Hz")
        data[k] = int(data[k])
    return data


def measured(scan, config, environment, seed, tick):
    """Apply post-return range gating and seeded distance-dependent losses.
    Visibility and rain are controlled perturbations, not calibrated weather models.
    """
    rain = environment["rain"]
    drop = config["dropout"]
    vis = environment["visibility"]
    upper = config["range_m"]
    if rain == 0 and drop == 0 and upper >= 100 and vis >= 2000:
        return scan
    p = scan.points
    distance = np.linalg.norm(p[:, :3] - [0, 0, 2.11], axis=1)
    keep = distance <= upper
    if drop or rain or vis < 2000:
        rng = np.random.default_rng([seed, tick, 282])
        decay = rain / 140 + max(0.0, 1 / vis - 1 / 2000)
        keep &= rng.random(len(distance)) < (1 - drop) * np.exp(-distance * decay)
    return Scan(scan.time_ns, p[keep].copy())
