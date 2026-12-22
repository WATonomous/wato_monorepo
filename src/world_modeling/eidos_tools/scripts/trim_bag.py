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
"""Copy selected topics of a bag without its first --start seconds.

The static transforms from before the cut are kept: they are written again at the cut as one message. The
script warns when the cut removes IMU samples with an orientation, which LISO's warmup may need.

Needs laserscan_bag_to_eidos.py in the same directory.

Example: trim_bag.py input_bag output_bag --start 25 --topics /hal/imu /hal/scan_points /tf_static
"""

import argparse

import rosbag2_py
from laserscan_bag_to_eidos import open_reader
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("input", help="bag to read")
    ap.add_argument("output", help="bag directory to create")
    ap.add_argument(
        "--start",
        type=float,
        required=True,
        help="seconds to drop, from the first message",
    )
    ap.add_argument("--topics", nargs="+", required=True, help="topics to copy")
    a = ap.parse_args()
    reader = open_reader(a.input, a.topics)
    metas = {m.name: m for m in reader.get_all_topics_and_types() if m.name in a.topics}
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=a.output, storage_id="mcap"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    for m in metas.values():
        writer.create_topic(m)
    imu_topics = {m.name for m in metas.values() if m.type == "sensor_msgs/msg/Imu"}
    t0 = cut = None
    static, counts = {}, {}  # static: child frame to its last transform before the cut
    oriented = {
        t: [0, 0] for t in imu_topics
    }  # IMU samples with orientation: [dropped, kept]
    while reader.has_next():
        topic, data, log_time = reader.read_next()
        t0 = t0 or log_time
        cut = cut or t0 + int(a.start * 1e9)
        if (
            topic in imu_topics
            and deserialize_message(data, Imu).orientation_covariance[0] >= 0.0
        ):
            oriented[topic][log_time >= cut] += 1
        if log_time < cut:
            if topic == "/tf_static":
                static.update(
                    (tf.child_frame_id, tf)
                    for tf in deserialize_message(data, TFMessage).transforms
                )
            continue
        if static:
            writer.write(
                "/tf_static",
                serialize_message(TFMessage(transforms=list(static.values()))),
                cut,
            )
            static.clear()
        writer.write(topic, data, log_time)
        counts[topic] = counts.get(topic, 0) + 1
    del writer
    for t in sorted(counts):
        print(f"  {t}: {counts[t]}")
    for t, (dropped, kept) in sorted(oriented.items()):
        if dropped:
            print(
                f"  WARNING: the cut removed {dropped} {t} samples with orientation; {kept} remain. "
                "LISO's IMU warmup then waits for a later oriented rest period or uses the accelerometer."
            )


if __name__ == "__main__":
    main()
