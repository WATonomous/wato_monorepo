#!/usr/bin/env python3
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
"""Copy an F1TENTH eidos input bag with two changes, to compare odometry sources.

  /hal/imu                   The mean gyro of the first --rest seconds is subtracted from every sample.
  /eidos/localization_odom   New: velocity in the body frame, differentiated from the poses of
                             /hal/localization/odom. These poses come from a known map, so do not score a
                             result made with this topic against /hal/localization/odom.

Needs laserscan_bag_to_eidos.py in the same directory.

Example: odom_test_bag.py input_bag output_bag --rest 4.0
"""

import argparse
import math

import numpy as np
import rosbag2_py
from laserscan_bag_to_eidos import open_reader
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Imu

LOC = "/hal/localization/odom"
OUT = "/eidos/localization_odom"


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("input", help="bag made by laserscan_bag_to_eidos.py")
    ap.add_argument("output", help="bag directory to create")
    ap.add_argument(
        "--rest",
        type=float,
        default=4.0,
        help="time the car stands still at the start, in s (default: %(default)s)",
    )
    ap.add_argument(
        "--half-window",
        type=int,
        default=4,
        help="poses on each side used to differentiate (default: %(default)s)",
    )
    a = ap.parse_args()

    gyro, t0, poses = [], None, []
    reader = open_reader(a.input, ["/hal/imu", LOC])
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == LOC:
            m = deserialize_message(data, Odometry)
            q, p = m.pose.pose.orientation, m.pose.pose.position
            poses.append(
                (
                    m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                    p.x,
                    p.y,
                    math.atan2(
                        2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
                    ),
                )
            )
            continue
        m = deserialize_message(data, Imu)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        t0 = t0 or t
        if t - t0 < a.rest:
            w = m.angular_velocity
            gyro.append((w.x, w.y, w.z))
    bias, std = np.mean(gyro, 0), np.std(gyro, 0)
    print(
        f"gyro bias {np.round(bias, 5)} rad/s from {len(gyro)} samples (std {np.round(std, 4)})"
    )

    P = np.array(poses)
    P[:, 3] = np.unwrap(P[:, 3])
    k, n = a.half_window, len(P)
    lo, hi = np.clip(np.arange(n) - k, 0, n - 1), np.clip(np.arange(n) + k, 0, n - 1)
    dt, d = P[hi, 0] - P[lo, 0], P[hi] - P[lo]
    yaw = 0.5 * (P[hi, 3] + P[lo, 3])
    vx = (np.cos(yaw) * d[:, 1] + np.sin(yaw) * d[:, 2]) / dt
    vy = (-np.sin(yaw) * d[:, 1] + np.cos(yaw) * d[:, 2]) / dt
    wz = d[:, 3] / dt
    print(
        f"derived velocity: |vx| max {abs(vx).max():.2f}, |vy| max {abs(vy).max():.2f}, |wz| max {abs(wz).max():.2f}"
    )

    reader = open_reader(a.input)
    metas = {m.name: m for m in reader.get_all_topics_and_types()}
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=a.output, storage_id="mcap"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    for m in metas.values():
        writer.create_topic(m)
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            id=0,
            name=OUT,
            type="nav_msgs/msg/Odometry",
            serialization_format="cdr",
            offered_qos_profiles=metas[LOC].offered_qos_profiles,
        )
    )
    i = 0
    while reader.has_next():
        topic, data, log_time = reader.read_next()
        if topic == "/hal/imu":
            m = deserialize_message(data, Imu)
            w = m.angular_velocity
            w.x, w.y, w.z = (
                w.x - float(bias[0]),
                w.y - float(bias[1]),
                w.z - float(bias[2]),
            )
            data = serialize_message(m)
        writer.write(topic, data, log_time)
        if topic == LOC:
            m = deserialize_message(data, Odometry)
            m.child_frame_id = "base_link"
            m.twist.twist.linear.x, m.twist.twist.linear.y = float(vx[i]), float(vy[i])
            m.twist.twist.angular.z = float(wz[i])
            writer.write(OUT, serialize_message(m), log_time)
            i += 1
    del writer
    print(f"{OUT}: {i} msgs")


if __name__ == "__main__":
    main()
