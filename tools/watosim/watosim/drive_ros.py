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
"""ROS 2 and MCAP adapters for the local, metric tile. No observer imagery on sensor topics."""

from __future__ import annotations

import math

import numpy as np

from .ros import COMMAND_TOPIC, RosBag, _header, _observations, _rotation, _tf


def intrinsics(w, h):
    return np.array(
        [
            [766.2778 * w / 960, 0.0, 483.9614 * w / 960],
            [0.0, 770.4855 * h / 768, 401.9297 * h / 768],
            [0.0, 0.0, 1.0],
        ]
    )


def messages(sim, frame, first, *, localization=False):
    ns = frame.time_ns
    for topic, name, msg in _observations(frame, first, not localization):
        if topic == "/tf_static":
            links = msg["transforms"]
            for edge in links:
                child = edge["child_frame_id"]
                if child == "lidar_cc":
                    edge["transform"]["translation"]["z"] = 2.11
                if child == "camera_pano_nn":
                    edge.update(
                        _tf(
                            ns,
                            "base_link",
                            child,
                            (0.241, 0.0, 1.977),
                            _rotation(-math.pi / 2, -math.pi / 2),
                        )
                    )
            links.append(_tf(ns, "base_link", "gnss", (-0.56, 0.0, 1.76)))
        if topic == "/tf":
            msg["transforms"][0]["transform"]["translation"]["z"] = sim.z
        if name == "sensor_msgs/CameraInfo":
            k = intrinsics(msg["width"], msg["height"])
            msg["k"] = k.ravel().tolist()
            msg["p"] = np.column_stack([k, np.zeros(3)]).ravel().tolist()
        if name == "nav_msgs/Odometry":
            msg["pose"]["pose"]["position"]["z"] = sim.z
        if name == "sensor_msgs/Imu":
            # The simulated INS measures level yaw and body accelerations. Feeding
            # a filtered heading back to the same filter would create a feedback loop.
            msg["orientation"] = _rotation(frame.ego.yaw)
            msg["linear_acceleration"]["y"] = frame.imu.yaw_rate * frame.ego.speed
        yield topic, name, msg
        if name == "nav_msgs/Odometry" and frame.tick % 3 == 0:
            # Ideal differential wheel encoder rates in the vehicle reference frame.
            yield "/wheel/odometry", name, dict(msg, header=_header(ns, "odom"))
    if frame.tick % 6 == 0:
        fix = sim.state()["fix"]
        yield (
            "/novatel/oem7/fix",
            "sensor_msgs/NavSatFix",
            {
                "header": _header(ns, "gnss"),
                "status": {"status": 0, "service": 1},
                "latitude": fix[0],
                "longitude": fix[1],
                "altitude": fix[2],
                "position_covariance": [0.0] * 9,
                "position_covariance_type": 0,
            },
        )


class TileBag:
    def __init__(self, path):
        self.bag = RosBag(str(path))
        self.first = True

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.bag.close()

    def write(self, sim, images):
        frame = sim.frame(images)
        for row in messages(sim, frame, self.first):
            self.bag._append(frame, *row)
        self.first = False
        self.bag._append(
            frame,
            COMMAND_TOPIC,
            "ackermann_msgs/AckermannDriveStamped",
            {
                "header": _header(frame.time_ns, "base_footprint"),
                "drive": {"speed": frame.command.speed, "steering_angle": frame.command.steer},
            },
        )
