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
"""Chrono tire callbacks over WATOSim's measured Z-up triangle grid."""

from __future__ import annotations

import math

import numpy as np

from .terrain import Terrain


class TerrainCoverageError(ValueError):
    """A tire queried unsupported terrain. End the drive or reset the plant."""


class ContactSurface:
    """Scalar equivalent of Terrain.height / normal, called at native tire rates."""

    def __init__(self, terrain: Terrain):
        self.x0, self.y0, self.x1, self.y1 = map(float, terrain.bounds)
        self.spacing = float(terrain.spacing)
        self.nx, self.ny = terrain.z.shape[0] - 2, terrain.z.shape[1] - 2
        self.z = terrain.z.astype(float)
        self.hits = terrain.hits > 0
        self._last = None
        self._result = None
        self.missing = None
        self.queries = 0

    def sample(self, x, y):
        """Return height and upward normal, or record an unsupported query."""
        if self._last == (x, y):
            return self._result
        self.queries += 1
        if self.x0 <= x <= self.x1 and self.y0 <= y <= self.y1:
            u = (x - self.x0) / self.spacing
            v = (y - self.y0) / self.spacing
            i, j = min(int(u), self.nx), min(int(v), self.ny)
            u, v = u - i, v - j
            k = int(u + v > 1)
            if self.hits[i + k, j + k] and self.hits[i + 1, j] and self.hits[i, j + 1]:
                dx = float(self.z[i + 1, j + k] - self.z[i, j + k])
                dy = float(self.z[i + k, j + 1] - self.z[i + k, j])
                h = float(self.z[i + k, j + k]) + (u - k) * dx + (v - k) * dy
                length = math.hypot(dx, dy, self.spacing)
                self._last = (x, y)
                self._result = h, (-dx / length, -dy / length, self.spacing / length)
                return self._result
        # Never propagate a Python exception through a C++ SWIG director. The
        # plant checks coverage after Synchronize and before the integration.
        if self.missing is None:
            self.missing = (x, y)
        return 0.0, (0.0, 0.0, 1.0)

    def require_coverage(self):
        if self.missing is not None:
            x, y = self.missing
            raise TerrainCoverageError(f"No measured tire support at ({x:.3f}, {y:.3f}) m")


def measured_terrain(chrono, vehicle, contact):
    """Instantiate a PyChrono director only when the native backend is active."""

    class MeasuredTerrain(vehicle.ChTerrain):
        def GetHeight(self, loc):
            return contact.sample(loc.x, loc.y)[0]

        def GetPoint(self, loc):
            return chrono.ChVector3d(loc.x, loc.y, contact.sample(loc.x, loc.y)[0])

        def GetNormal(self, loc):
            return chrono.ChVector3d(*contact.sample(loc.x, loc.y)[1])

        def GetCoefficientFriction(self, loc):
            return 0.9

    return MeasuredTerrain()


def spawn_plane(car, chrono, contact, start, origin):
    """Fit the ground plane under the settled wheel centres at the spawn."""
    forward = car.GetRot().GetAxisX()
    heading = math.atan2(forward.y, forward.x)
    unyaw = chrono.QuatFromAngleZ(-heading)
    c, s = math.cos(start.yaw), math.sin(start.yaw)
    coords = []
    heights = []
    for axle in (0, 1):
        for side in (0, 1):
            pos = unyaw.Rotate(car.GetSpindlePos(axle, side) - origin)
            x = start.x + pos.x * c - pos.y * s
            y = start.y + pos.x * s + pos.y * c
            heights.append(contact.sample(x, y)[0])
            coords.append((pos.x, pos.y, 1.0))
    contact.require_coverage()
    dx, dy, h = np.linalg.lstsq(coords, heights, rcond=None)[0]
    pitch = math.atan(dx)
    roll = math.atan(dy * math.cos(pitch))
    tilt = chrono.QuatFromAngleY(-pitch) * chrono.QuatFromAngleX(roll)
    orientation = chrono.QuatFromAngleZ(start.yaw) * tilt * unyaw
    target = chrono.ChVector3d(start.x, start.y, h + origin.z * math.hypot(dx, dy, 1.0))
    return target, orientation
