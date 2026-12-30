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
"""Values at subsystem boundaries. SI units. Map +X east, +Y north and yaw CCW."""

from dataclasses import dataclass

import numpy as np

XY = tuple[float, float]


@dataclass(frozen=True, slots=True)
class Pose:
    x: float
    y: float
    yaw: float
    speed: float = 0.0


@dataclass(frozen=True, slots=True)
class Body:
    id: str
    kind: str
    pose: Pose
    length: float
    width: float
    height: float


@dataclass(frozen=True, slots=True)
class Scan:
    time_ns: int
    points: np.ndarray


@dataclass(frozen=True, slots=True)
class Imu:
    accel: float
    yaw_rate: float


@dataclass(frozen=True, slots=True)
class Command:
    speed: float
    steer: float


@dataclass(frozen=True, slots=True)
class Track:
    id: int
    x: float
    y: float
    vx: float
    vy: float
    radius: float


@dataclass(frozen=True, slots=True)
class Plan:
    path: tuple[XY, ...]
    target_speed: float
    reason: str


@dataclass(frozen=True, slots=True)
class Frame:
    tick: int
    time_ns: int
    ego: Pose
    bodies: tuple[Body, ...]
    scan: Scan | None
    imu: Imu
    estimate: Pose
    tracks: tuple[Track, ...]
    plan: Plan
    command: Command
    images: dict[str, np.ndarray]
