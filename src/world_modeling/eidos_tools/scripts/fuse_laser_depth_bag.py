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
"""Add /eidos/points (2D laser plus depth camera, or laser only) to a bag made by depth_bag_to_eidos.py.

The cloud is in the `laser` frame with fields x, y, z, rgb. In fused mode there is one cloud per depth cloud,
with the nearest scan and no motion compensation; in laser mode there is one per scan.

--heights writes copies of each laser point at several heights. They are not measurements: they assume
vertical walls, and give GICP a horizontal surface normal. The camera pose comes from the --cam-* options
(fitted to one car), not from /tf_static.

Needs laserscan_bag_to_eidos.py in the same directory.

Example: fuse_laser_depth_bag.py input_bag output_bag --mode fused
"""

import argparse

import numpy as np
import rosbag2_py
from laserscan_bag_to_eidos import open_reader
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import PointCloud2, PointField

DT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")])


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def stack(scan, heights):
    out = np.zeros(len(scan) * len(heights), DT)
    for i, h in enumerate(heights):
        s = slice(i * len(scan), (i + 1) * len(scan))
        out["x"][s], out["y"][s], out["z"][s] = scan[:, 0], scan[:, 1], h
        out["rgb"][s] = 0xF5774D if h == 0.0 else 0x7A3B26
    return out


def to_msg(points, header):
    c = PointCloud2()
    c.header.stamp, c.header.frame_id = header.stamp, "laser"
    c.height, c.width, c.is_dense = 1, len(points), True
    c.fields = [
        PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i, n in enumerate(("x", "y", "z", "rgb"))
    ]
    c.point_step, c.row_step = 16, 16 * len(points)
    c.data = points.tobytes()
    return c


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("input", help="bag made by depth_bag_to_eidos.py")
    ap.add_argument("output", help="bag directory to create")
    ap.add_argument(
        "--mode",
        choices=["fused", "laser"],
        required=True,
        help="laser plus depth camera, or laser only",
    )
    ap.add_argument(
        "--heights",
        type=float,
        nargs="+",
        default=[0.0],
        help="heights to write each laser point at, in m (default: %(default)s)",
    )
    ap.add_argument(
        "--cam-yaw-deg",
        type=float,
        default=-0.72,
        help="yaw of the camera relative to the laser, in deg (default: %(default)s)",
    )
    ap.add_argument(
        "--cam-dx",
        type=float,
        default=0.02,
        help="camera position in the laser frame, x in m (default: %(default)s)",
    )
    ap.add_argument(
        "--cam-dy",
        type=float,
        default=0.02,
        help="camera position in the laser frame, y in m (default: %(default)s)",
    )
    ap.add_argument(
        "--cam-dz",
        type=float,
        default=0.052,
        help="camera height above the laser, in m (default: %(default)s)",
    )
    args = ap.parse_args()
    cy, sy = np.cos(np.radians(args.cam_yaw_deg)), np.sin(np.radians(args.cam_yaw_deg))

    scans = []
    reader = open_reader(args.input, ["/hal/scan_points"])
    while reader.has_next():
        m = deserialize_message(reader.read_next()[1], PointCloud2)
        xyz = np.frombuffer(bytes(m.data), "<f4").reshape(-1, 3)
        scans.append(
            (stamp(m), np.unique(xyz[:, :2], axis=0))
        )  # one copy per return: drop height layers
    scan_t = np.array([s[0] for s in scans])

    reader = open_reader(args.input)
    metas = {m.name: m for m in reader.get_all_topics_and_types()}
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=args.output, storage_id="mcap"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    for m in metas.values():
        writer.create_topic(m)
    qos = metas["/camera/points"].offered_qos_profiles
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            id=0,
            name="/eidos/points",
            type="sensor_msgs/msg/PointCloud2",
            serialization_format="cdr",
            offered_qos_profiles=qos,
        )
    )
    n, skew = [], []
    src = "/camera/points" if args.mode == "fused" else "/hal/scan_points"
    while reader.has_next():
        topic, data, log_time = reader.read_next()
        writer.write(topic, data, log_time)
        if topic != src:
            continue
        m = deserialize_message(data, PointCloud2)
        i = int(np.argmin(np.abs(scan_t - stamp(m))))
        pts = stack(scans[i][1], args.heights)
        skew.append(abs(scan_t[i] - stamp(m)))
        if args.mode == "fused":
            d = np.frombuffer(bytes(m.data), DT)
            fwd, left, up = (
                d["z"],
                -d["x"],
                -d["y"],
            )  # optical frame to x forward, y left, z up
            q = np.zeros(len(d), DT)
            q["x"] = cy * fwd - sy * left + args.cam_dx
            q["y"] = sy * fwd + cy * left + args.cam_dy
            q["z"] = up + args.cam_dz
            q["rgb"] = d["rgb"]
            pts = np.concatenate([q, pts])
        n.append(len(pts))
        writer.write(
            "/eidos/points", serialize_message(to_msg(pts, m.header)), log_time
        )
    del writer
    print(
        f"{args.mode}, heights {args.heights}: {len(n)} clouds, {np.mean(n):.0f} points on average, "
        f"scan skew median {1e3 * np.median(skew):.1f} ms max {1e3 * max(skew):.1f} ms"
    )


if __name__ == "__main__":
    main()
