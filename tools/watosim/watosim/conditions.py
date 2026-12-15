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


def weather(value=None):
    return settings(
        value,
        {
            "rain": (0.0, 0.0, 1.0),
            "visibility": (2000.0, 20.0, 2000.0),
            "exposure": (0.0, -2.0, 2.0),
        },
    )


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
