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
"""Embree sensor access and a two-direction, rate-limited ring geometry test."""

from __future__ import annotations

import hashlib
import math

import numpy as np

from .dynamics import TICK_HZ, WHEELBASE, Vehicle, stamp
from .ring_network import EDGE
from .tile_lidar import _CORNERS, _FACES, _TRI, TileLidar, _actor_contact, _overlap
from .types import Command


class RingScanner:
    """Same roof rays and moving-volume tests as TileLidar on a closed ribbon."""

    capture = TileLidar.capture

    def __init__(self, network, *, include_unconfirmed=False):
        from embreex.mesh_construction import TriangleMesh
        from embreex.rtcore_scene import EmbreeScene
        from scipy.spatial import cKDTree

        self.network = network
        self.scene = EmbreeScene()
        self._meshes = []

        def add(xyz, tri):
            self._meshes.append(
                TriangleMesh(
                    self.scene,
                    np.ascontiguousarray(xyz, np.float32),
                    np.ascontiguousarray(tri, np.int32),
                )
            )

        add(*network.triangles())
        cells = network.obstacles
        if include_unconfirmed:
            cells = np.vstack((cells, network.unconfirmed))
        self.cells = cells
        self.tree = cKDTree(cells[:, :2])
        if len(cells):
            xyz = (cells[:, None, :] + _CORNERS * EDGE).reshape(-1, 3)
            tris = _FACES[:, _TRI].reshape(-1, 3)
            faces = (8 * np.arange(len(cells), dtype=np.int32)[:, None, None] + tris).reshape(-1, 3)
            add(xyz, faces)
        az, el = np.meshgrid(np.arange(720) * math.pi / 360, np.deg2rad(np.linspace(-25, 15, 32)))
        self.rays = (
            np.stack((np.cos(az) * np.cos(el), np.sin(az) * np.cos(el), np.sin(el)), axis=-1)
            .reshape(-1, 3)
            .astype("f4")
        )

    def _z(self, pose):
        s, d = self.network.project([pose.x, pose.y])
        return float(self.network.sample(s, d)[2])

    def contacts(self, pose, actors=()):
        _, d = self.network.project([pose.x, pose.y])
        labels = []
        if abs(d) > self.network.width - 0.91:
            labels.append("road_edge")
        if abs(d) > self.network.width:
            return labels
        z = self._z(pose)
        cells = self.cells[self.tree.query_ball_point([pose.x, pose.y], 2.5)]
        if len(cells):
            near = cells[(cells[:, 2] > z + 0.12 - EDGE / 2) & (cells[:, 2] < z + 2.2 + EDGE / 2)]
            if len(near) and _overlap(near[:, :2], np.full(2, EDGE / 2), pose).any():
                labels.append("static")
        labels.extend("actor:" + a["id"] for a in actors if _actor_contact(pose, z, a))
        return labels


def lap(network, reverse=False, scans=32, *, include_unconfirmed=False):
    """Drive a full loop with a geometric steering law and sparse diagnostic scans.

    This tests continuity, contact and sensing. It is not the WATO planner.
    """
    if not 1 <= scans <= 2048:
        raise ValueError("Choose 1 to 2048 scans")
    direction = -1 if reverse else 1
    offset = -direction * network.width * 0.5
    sensor = RingScanner(network, include_unconfirmed=include_unconfirmed)
    vehicle = Vehicle(network.pose(0, reverse=reverse), full_stop=True)
    stations, dist = network.project(network.stops.mean(axis=1))
    stops = sorted((direction * stations[abs(dist) < network.width]) % network.length)
    # Stop 2.5 m ahead of the axle centre, hold 0.75 s once stationary.
    steps = 0
    dwell = 0
    minimum = math.inf
    error = []
    clearance = 0
    progress = 0.0
    count = 0
    points = []
    digest = hashlib.sha256()
    for tick in range(700 * TICK_HZ):
        p = vehicle.pose
        station, d = network.project([p.x, p.y])
        travel = direction * (station - progress * direction)
        progress += (travel + network.length / 2) % network.length - network.length / 2
        if progress >= network.length:
            break
        if tick % 3 == 0:
            error.append(abs(float(d) - offset))
            contacts = sensor.contacts(p)
            if contacts:
                clearance += 1
            target = network.sample(station + direction * (4.0 + p.speed * 0.33), offset)
            beta = math.atan2(target[1] - p.y, target[0] - p.x) - p.yaw
            lookahead = math.hypot(target[0] - p.x, target[1] - p.y)
            steer = math.atan2(2 * WHEELBASE * math.sin(beta), lookahead)
            speed = 7.5
            if steps < len(stops):
                gap = stops[steps] - progress - 2.5
                speed = min(speed, max(0.0, math.sqrt(2 * 1.8 * max(0.0, gap)) - 0.68))
                if gap < 0.23:
                    speed = 0.0
                if p.speed < 1e-6 and speed == 0.0:
                    dwell += 3
                    if dwell >= 45:
                        minimum = min(minimum, gap + 2.5)
                        dwell = 0
                        steps += 1
            vehicle.submit(Command(speed, steer), stamp(tick))
        if count < scans and progress >= count * network.length / scans - 1e-6:
            sweep = sensor.capture(p, stamp(tick))
            points.append(len(sweep.points))
            digest.update(sweep.points.tobytes())
            count += 1
        vehicle.step()
    else:
        raise RuntimeError("Lap failed to complete")
    return {
        "reverse": reverse,
        "seconds": tick / TICK_HZ,
        "ticks": tick,
        "completed": True,
        "measured_stations": int(np.count_nonzero(network.evidence.max(1) >= 2)),
        "contact_samples": clearance,
        "include_unconfirmed": include_unconfirmed,
        "scan_obstacle_cells": len(sensor.cells),
        "stops": steps,
        "through_stop_lines": len(stops),
        "closest_stopped_center_m": minimum if steps else None,
        "scans": len(points),
        "returns": sum(points),
        "scan_sha256": digest.hexdigest(),
        "max_lateral_error_m": max(error),
        "rms_lateral_error_m": float(np.sqrt(np.mean(np.square(error)))),
    }
