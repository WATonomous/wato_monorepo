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
"""Decode the v0.1 simulator's specific ROS sensor contract, without truth labels."""

import math

import numpy as np

from .types import Pose, Scan


def stamp_ns(msg):
    stamp = msg.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def decode_scan(msg) -> Scan:
    fields = [(f.name, f.offset, f.datatype, f.count) for f in msg.fields]
    expected = [(name, 4 * i, 7, 1) for i, name in enumerate(("x", "y", "z", "intensity"))]
    if (
        msg.header.frame_id != "lidar_cc"
        or fields != expected
        or msg.is_bigendian
        or msg.point_step != 16
        or msg.height != 1
        or msg.row_step != 16 * msg.width
        or len(msg.data) != msg.row_step
    ):
        raise ValueError("Expected a WATOSim roof scan of packed float32 XYZI points")
    points = np.frombuffer(bytes(msg.data), "<f4").reshape(-1, 4)
    if not np.isfinite(points).all():
        raise ValueError("Non-finite roof scan")
    return Scan(stamp_ns(msg), points)


def decode_pose(msg) -> Pose:
    if msg.header.frame_id != "map" or msg.child_frame_id != "base_footprint":
        raise ValueError("Expected WATOSim map to base_footprint odometry")
    pos, q = msg.pose.pose.position, msg.pose.pose.orientation
    if (
        abs(q.x) > 1e-5
        or abs(q.y) > 1e-5
        or not math.isclose(math.hypot(q.z, q.w), 1, abs_tol=1e-5)
    ):
        raise ValueError("Expected a normalized, yaw-only orientation")
    return Pose(pos.x, pos.y, 2 * math.atan2(q.z, q.w), msg.twist.twist.linear.x)
