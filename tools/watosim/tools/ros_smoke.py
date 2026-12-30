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
"""Exercise the live bridge and a second ROS 2 node inside an isolated test container."""

import json
import os
import time
from collections import Counter
from contextlib import closing

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, CompressedImage, Imu, PointCloud2
from tf2_msgs.msg import TFMessage

from watosim.ros import COMMAND_TOPIC, LiveRos
from watosim.runtime import Options, Simulator
from watosim.scenario import Scenario


def main():
    if os.getenv("WATOSIM_ISOLATED_TEST") != "1":
        raise SystemExit("Run in an isolated test container as shown in docs/integrations.md")
    rclpy.init()
    node = rclpy.create_node("watosim_observer")
    out = node.create_publisher(AckermannDriveStamped, COMMAND_TOPIC, 1)
    counts = Counter()
    seen = {}
    streams = {
        "/tf_static": TFMessage,
        "/tf": TFMessage,
        "/clock": Clock,
        "/world_modeling/slam/odometry": Odometry,
        "/novatel/oem7/imu/data": Imu,
        "/camera_pano_nn/image_rect_compressed": CompressedImage,
        "/camera_pano_nn/camera_info": CameraInfo,
        "/lidar_cc/velodyne_points": PointCloud2,
    }

    def observe(topic, message):
        counts[topic] += 1
        seen[topic] = message
        if isinstance(message, PointCloud2):
            assert message.width > 0 and len(message.data) == 16 * message.width
            command = AckermannDriveStamped()
            command.drive.speed = 3.0
            out.publish(command)

    def receiver(topic):
        def receive(msg):
            observe(topic, msg)

        return receive

    for name, cls in streams.items():
        qos = (
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            if name == "/tf_static"
            else 5
        )
        node.create_subscription(cls, name, receiver(name), qos)
    sim = Simulator(Scenario.load("empty", duration=3), Options(cameras=("front",), fps=5))
    try:
        with closing(LiveRos(timeout_sec=0.001)) as bridge:
            start = time.monotonic()
            for frame in sim.frames(lambda tick: bridge.command()):
                bridge.write(frame)
                deadline = start + (frame.tick + 1) / 60
                while time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.001)
        print(json.dumps({"received": counts, "final_speed_mps": frame.ego.speed}, indent=2))
        assert set(counts) == set(streams)
        assert counts["/lidar_cc/velodyne_points"] >= 10
        assert bytes(seen["/camera_pano_nn/image_rect_compressed"].data).startswith(b"\xff\xd8")
        assert frame.command.speed == 3.0 and abs(frame.ego.speed - 3.0) < 0.15
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
