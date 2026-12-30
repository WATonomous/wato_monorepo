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
"""WATO integration on simulated sensors. Only runs inside the isolated Jazzy image."""

from __future__ import annotations

import ctypes
import math
from collections import Counter

import numpy as np

from .dynamics import TICK_HZ, propagate
from .types import Pose, Scan
from .wato_bridge import ODOM, _publish_estimate


def planar_transform(t):
    q = t.rotation
    return (
        t.translation.x,
        t.translation.y,
        math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
    )


def compose(global_tf, local_tf, speed):
    x, y, yaw = global_tf
    a, b, angle = local_tf
    c, s = math.cos(yaw), math.sin(yaw)
    return Pose(
        x + c * a - s * b,
        y + s * a + c * b,
        math.remainder(yaw + angle, 2 * math.pi),
        max(0.0, speed),
    )


def costmap(points, heights, capture, origin):
    """Map-aligned 20 cm occupancy from *segmented* returns in the sensor frame."""
    cloud = np.asarray(points, dtype=float)
    valid = np.isfinite(cloud).all(axis=1) & (heights > 0.24) & (heights < 2.25)
    x, y = cloud[valid, :2].T
    c, s = math.cos(capture.yaw), math.sin(capture.yaw)
    ix = np.floor((capture.x + c * x - s * y - origin[0]) * 5).astype(int)
    iy = np.floor((capture.y + s * x + c * y - origin[1]) * 5).astype(int)
    keep = (ix >= 0) & (iy >= 0) & (ix < 240) & (iy < 160)
    grid = np.zeros((160, 240), np.int8)
    grid[iy[keep], ix[keep]] = 100
    return grid


class WatoPlan:
    def __init__(self):
        d = ctypes.c_double
        i = ctypes.c_int
        try:
            self.compute = ctypes.CDLL("libwatosim_trajectory.so").velocity_plan
        except (OSError, AttributeError) as exc:
            raise RuntimeError(
                "The drive bridge needs libwatosim_trajectory.so. Rebuild and source the EVE "
                "image as described in docs/eve.md."
            ) from exc
        matrix = np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")
        self.compute.argtypes = [
            matrix,
            i,
            np.ctypeslib.ndpointer(dtype=np.int8, flags="C_CONTIGUOUS"),
            i,
            i,
            d,
            d,
            d,
            d,
            d,
            matrix,
        ]
        self.compute.restype = i

    def __call__(self, xy, p, grid, origin, limit):
        xy = np.asarray(xy, dtype=np.float64)
        if xy.ndim != 2 or xy.shape[1] != 2 or len(xy) < 2 or not np.isfinite(xy).all():
            raise ValueError("Expected at least two finite XY waypoints")
        if grid.ndim != 2 or not grid.size or len(origin) != 2:
            raise ValueError("Expected a nonempty occupancy grid and XY origin")
        steps = np.diff(xy, axis=0)
        yaw = np.arctan2(steps[:, 1], steps[:, 0])
        line = np.ascontiguousarray(np.column_stack((xy, np.r_[yaw, yaw[-1]])), np.float64)
        v = np.empty(len(line), np.float64)
        code = self.compute(
            line, len(line), grid, grid.shape[1], grid.shape[0], 0.2, *origin, limit, p.speed, v
        )
        if code or not np.isfinite(v).all() or np.min(v) < 0 or np.max(v) > limit + 0.0001:
            raise RuntimeError(f"Invalid WATO TrajectoryCore output ({code})")
        return v


class Feedback:
    """Route all dynamic transforms through Eidos. Stop on missing or stale data."""

    def __init__(self, node, ekf_input):
        from nav_msgs.msg import Odometry
        from tf2_msgs.msg import TFMessage

        self.eve = None
        self.input = ekf_input
        self.plan = WatoPlan()
        self.frames = {}
        self.count = Counter()
        self.tick = 0
        self.speed = None
        self.previous = None
        self.pose = None
        self.error = []
        self.profile = None
        self.node = node
        node.create_subscription(TFMessage, "/tf", self.transforms, 20)
        node.create_subscription(Odometry, ODOM, self.odom, 10)

    def odom(self, msg):
        if msg.header.frame_id == "odom" and msg.child_frame_id == "base_footprint":
            self.speed = self.tick, msg.twist.twist.linear.x
            self.count["filtered_speed"] += 1

    def transforms(self, msg):
        for t in msg.transforms:
            pair = t.header.frame_id + "->" + t.child_frame_id
            if pair in ("map->odom", "odom->base_footprint"):
                self.frames[pair] = (self.tick, planar_transform(t.transform))
                self.count[pair] += 1

    def before(self, sim):
        self.tick = sim.tick
        self.profile = None
        self.previous = (
            sim.spawn if self.previous is None else propagate(self.previous, sim.imu, 1 / TICK_HZ)
        )
        if self.eve:
            self.previous = self.eve.correct(sim, self.previous)
        _publish_estimate(self.input, self.previous, sim.imu.yaw_rate, sim.tick * 10**9 // TICK_HZ)
        self.pose = None
        if len(self.frames) == 2 and self.speed:
            t, m = self.frames["map->odom"]
            u, o = self.frames["odom->base_footprint"]
            if self.tick - min(t, u, self.speed[0]) <= 15:
                p = compose(m, o, self.speed[1])
                if (
                    math.isfinite(p.x + p.y + p.yaw + p.speed)
                    and abs(p.x - self.previous.x) < 4
                    and abs(p.y - self.previous.y) < 4
                ):
                    self.pose = p
                    self.count["localized"] += 1
                    self.error.append(
                        math.hypot(sim.vehicle.pose.x - p.x, sim.vehicle.pose.y - p.y)
                    )
        # During initialization a scan can be stamped with the integrated wheel/IMU input.
        # No moving command can be issued until a fresh filter solution arrives.
        sim.estimate = self.pose or self.previous

    def update(self, sim, segmented):
        if self.pose is None or segmented is None:
            self.count["waiting"] += 1
            return False
        ns, q, xyz = segmented
        if sim.tick * 10**9 // 60 - ns >= 350_000_000:
            self.count["stale_cloud"] += 1
            return False
        if sim.tick % 2:
            return True
        p = self.pose
        origin = (p.x - 6.0, p.y - 16.0)
        heights = sim.lidar.above_ground(q, Scan(ns, xyz))
        grid = costmap(xyz, heights, q, origin)
        v = self.plan(sim.plan_line, p, grid, origin, sim.plan.target_speed)
        self.profile = v
        self.count["trajectory_core_calls"] += 1
        self.count["occupied_cells"] += int(np.count_nonzero(grid))
        self.count["profiled_points"] += len(v)
        self.count["obstacle_or_curve_limits"] += int(np.count_nonzero(v[1:] + 0.01 < v[:-1]))
        return True

    def report(self):
        return {
            "perception": "patchworkpp",
            "localization": "eidos_transform",
            "planner": "trajectory_planner::TrajectoryCore",
            "control": "mpc_controller",
            "counts": dict(self.count),
            "position_rmse_m": float(np.sqrt(np.mean(np.square(self.error))))
            if self.error
            else None,
            "odom_publishers": [p.node_name for p in self.node.get_publishers_info_by_topic(ODOM)],
        }
