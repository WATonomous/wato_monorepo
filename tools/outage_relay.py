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
"""Republish a sensor topic with outage windows cut out, to test eidos without that sensor for a while.

    outage_relay.py --origin <bag start, s since epoch> --windows 130:200[,250:260] \
        --input /novatel/oem7/fix --output /eval/gps_fix --type sensor_msgs/msg/NavSatFix

A message is dropped when its header stamp, in seconds after --origin, falls in any window. Messages
are passed on still serialized (only the stamp is read), so large ones such as lidar scans cost
little. The message type must start with a std_msgs/Header (NavSatFix, PointCloud2, Imu, ...).

Point the consumers that should lose the sensor at --output; anything else can keep the original
topic (e.g. MultiViewOdometryFactor's keyframe timing on the GNSS, so keyframes do not change between
runs with and without a GPS outage). Used by tools/eidos_visual_eval.sh (GPS_OUTAGE, LIDAR_OUTAGE).
"""

import argparse
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message


def parse_windows(text: str):
    windows = []
    for part in text.split(","):
        start, end = (float(v) for v in part.split(":"))
        if end <= start:
            raise ValueError(f"window {part}: end must be after start")
        windows.append((start, end))
    return windows


def header_stamp(raw: bytes) -> float:
    """Stamp of a serialized (CDR) message whose first field is a std_msgs/Header."""
    order = (
        "little" if raw[1] & 1 else "big"
    )  # encapsulation: 0x0001 CDR_LE, 0x0000 CDR_BE
    sec = int.from_bytes(raw[4:8], order, signed=True)
    nanosec = int.from_bytes(raw[8:12], order, signed=False)
    return sec + 1e-9 * nanosec


class OutageRelay(Node):
    def __init__(self, args):
        super().__init__("outage_relay_" + args.output.strip("/").replace("/", "_"))
        self.origin = args.origin
        self.windows = parse_windows(args.windows)
        self.passed = self.dropped = 0
        msg_type = get_message(args.type)
        self.pub = self.create_publisher(msg_type, args.output, qos_profile_sensor_data)
        self.create_subscription(
            msg_type, args.input, self.on_message, qos_profile_sensor_data, raw=True
        )
        self.get_logger().info(
            f"{args.input} -> {args.output} ({args.type}), dropping "
            + ", ".join(f"{a:.1f}-{b:.1f} s" for a, b in self.windows)
            + f" after {self.origin:.3f}"
        )

    def on_message(self, raw: bytes):
        t = header_stamp(raw) - self.origin
        if any(a <= t < b for a, b in self.windows):
            self.dropped += 1
        else:
            self.passed += 1
            self.pub.publish(raw)
        if (self.passed + self.dropped) % 1000 == 0:
            self.get_logger().info(f"passed {self.passed}, dropped {self.dropped}")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--origin", type=float, required=True)
    parser.add_argument("--windows", required=True)
    parser.add_argument("--input", default="/novatel/oem7/fix")
    parser.add_argument("--output", default="/eval/gps_fix")
    parser.add_argument("--type", default="sensor_msgs/msg/NavSatFix")
    args = parser.parse_args(argv)
    rclpy.init()
    node = OutageRelay(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        print(f"done: passed {node.passed}, dropped {node.dropped}", flush=True)
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except Exception:  # noqa: BLE001 - the interrupt may have shut the context down already
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
