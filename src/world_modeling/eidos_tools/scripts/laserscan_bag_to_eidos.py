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
"""Make an eidos input bag from a bag with a 2D laser and an IMU without orientation (e.g. F1TENTH).

The input is only read. The output holds:
  <scan topic>_points  PointCloud2 (x, y, z) per LaserScan, without invalid ranges. Each return is written
                       once per --heights value.
  <imu topic>          Unchanged, except that samples in rest periods get the roll and pitch of that period's
                       mean acceleration and orientation_covariance[0] = 0. LISO's warmup uses it.
  /tf_static           Copied as it is.
  --copy topics        Copied as they are.

Keep the default flat cloud: extra --heights are invented points that assume vertical walls, and they make
GICP fail more often. If you use them, space them wider than LISO's scan_ds_resolution. Scan2DFactor reads
the LaserScan directly and is the better front end for a 2D laser.

A rest period counts when the gyro RMS of --min-stationary samples in a row is below --stationary-gyro,
which is LISO's warmup test. The script fails when there is none. Start eidos before playing the bag, or it
misses the rest period at the start.

Example: laserscan_bag_to_eidos.py input_bag output_bag
"""

import argparse
import math
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Imu, LaserScan, PointCloud2, PointField
from tf2_msgs.msg import TFMessage


# ---------------------------------------------------------------- quaternion helpers (x, y, z, w)
def q_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def q_to_rot(q):
    x, y, z, w = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def q_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


# ---------------------------------------------------------------- bag helpers
def open_reader(uri, topics=None):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=uri, storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    if topics:
        reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    return reader


def static_rotation(bag, parent, child):
    """Rotation parent <- child composed from /tf_static (translations are not needed)."""
    reader = open_reader(bag, ["/tf_static"])
    edges = {}
    while reader.has_next():
        for tf in deserialize_message(reader.read_next()[1], TFMessage).transforms:
            r = tf.transform.rotation
            edges[tf.child_frame_id] = (tf.header.frame_id, (r.x, r.y, r.z, r.w))
    q, frame, chain = (0.0, 0.0, 0.0, 1.0), child, [child]
    while frame != parent:
        if frame not in edges:
            sys.exit(f"/tf_static has no chain {parent} -> {child} (stuck at {frame})")
        frame, q_edge = edges[frame]
        q = q_mul(q_edge, q)
        chain.append(frame)
    print(
        f"  {parent} <- {child} via {' <- '.join(reversed(chain))}: q = {tuple(round(v, 6) for v in q)}"
    )
    return q


def runs(mask):
    """(start, end) index pairs, end exclusive, of the runs of True in a boolean array."""
    edges = np.flatnonzero(np.diff(np.r_[0, np.asarray(mask, dtype=np.int8), 0]))
    return list(zip(edges[::2], edges[1::2]))


def rest_periods(gyro_norm, threshold, window, min_samples):
    """Rest periods of an IMU stream as (start, end, best_rms) triples (index range, end exclusive).

    A sample is at rest when the median |gyro| over a centred window of `window` samples is under
    `threshold`; the median ignores isolated noise spikes. best_rms is the lowest RMS of |gyro| over any
    `min_samples` consecutive samples inside the period (inf if the period is shorter), which is the
    quantity LISO's warmup compares with its threshold.
    """
    half = max(window, 1) // 2
    padded = np.pad(gyro_norm, half, mode="edge")
    median = np.median(
        np.lib.stride_tricks.sliding_window_view(padded, 2 * half + 1), axis=1
    )
    csum = np.r_[0.0, np.cumsum(np.asarray(gyro_norm, dtype=np.float64) ** 2)]
    n = max(min_samples, 1)
    periods = []
    for start, end in runs(median < threshold):
        best = math.inf
        if end - start >= n:
            sums = csum[start + n : end + 1] - csum[start : end + 1 - n]
            best = math.sqrt(max(float(sums.min()), 0.0) / n)
        periods.append((start, end, best))
    return periods


def scan_to_cloud(scan, heights=(0.0,)):
    r = np.asarray(scan.ranges, dtype=np.float32)
    ang = scan.angle_min + scan.angle_increment * np.arange(len(r), dtype=np.float64)
    keep = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max)
    n = int(keep.sum())
    pts = np.zeros((n * len(heights), 3), dtype=np.float32)
    for i, h in enumerate(heights):  # one copy of the scan per height, layer by layer
        pts[i * n : (i + 1) * n, 0] = r[keep] * np.cos(ang[keep])
        pts[i * n : (i + 1) * n, 1] = r[keep] * np.sin(ang[keep])
        pts[i * n : (i + 1) * n, 2] = h

    cloud = PointCloud2()
    cloud.header = scan.header
    cloud.height = 1
    cloud.width = pts.shape[0]
    cloud.fields = [
        PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i, n in enumerate("xyz")
    ]
    cloud.is_bigendian = False
    cloud.point_step = 12
    cloud.row_step = 12 * cloud.width
    cloud.is_dense = True
    cloud.data = pts.tobytes()
    return cloud


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("input", help="bag directory to read")
    ap.add_argument("output", help="bag directory to create")
    ap.add_argument(
        "--scan-topic",
        default="/hal/scan",
        help="LaserScan topic (default: %(default)s)",
    )
    ap.add_argument(
        "--imu-topic", default="/hal/imu", help="Imu topic (default: %(default)s)"
    )
    ap.add_argument(
        "--base-frame",
        default="base_link",
        help="vehicle frame; roll and pitch are computed in it (default: %(default)s)",
    )
    ap.add_argument(
        "--heights",
        type=float,
        nargs="+",
        default=[0.0],
        help="heights in the laser frame to write each return at, in m (default: %(default)s)",
    )
    ap.add_argument(
        "--stationary-gyro",
        type=float,
        default=0.02,
        help="gyro RMS below which the IMU is at rest, in rad/s; use LISO's stationary_gyr_threshold (default: %(default)s)",
    )
    ap.add_argument(
        "--min-stationary",
        type=int,
        default=250,
        help="samples in a row that must be at rest; not below LISO's initialization.warmup_samples (default: %(default)s)",
    )
    ap.add_argument(
        "--rest-window",
        type=int,
        default=25,
        help="samples in the sliding median that finds rest periods (default: %(default)s)",
    )
    ap.add_argument(
        "--copy",
        nargs="*",
        default=["/hal/odom", "/hal/localization/odom"],
        help="topics to copy (default: %(default)s)",
    )
    args = ap.parse_args()
    cloud_topic = args.scan_topic.rstrip("/") + "_points"

    # ---- Pass 1: IMU rest periods -> gravity-aligned orientation per period
    print("==> Pass 1: IMU rest periods")
    reader = open_reader(args.input, [args.imu_topic])
    imu_frame, stamps, acc, gyr = None, [], [], []
    while reader.has_next():
        msg = deserialize_message(reader.read_next()[1], Imu)
        imu_frame = imu_frame or msg.header.frame_id
        stamps.append(msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec)
        a, w = msg.linear_acceleration, msg.angular_velocity
        acc.append((a.x, a.y, a.z))
        gyr.append((w.x, w.y, w.z))
    del reader
    if not acc:
        sys.exit(f"input bag has no {args.imu_topic} messages")
    stamps, acc = np.array(stamps), np.array(acc)
    gyro_norm = np.linalg.norm(np.array(gyr), axis=1)

    periods = rest_periods(
        gyro_norm, args.stationary_gyro, args.rest_window, args.min_stationary
    )
    used = [p for p in periods if p[2] < args.stationary_gyro]
    print(
        f"  {len(periods)} rest periods, {len(used)} with {args.min_stationary} samples of gyro RMS "
        f"under {args.stationary_gyro} rad/s"
    )
    if not used:
        best = min((p[2] for p in periods), default=math.inf)
        sys.exit(
            f"no rest period has {args.min_stationary} IMU samples with a gyro RMS under "
            f"{args.stationary_gyro} rad/s (lowest: {best:.4f} rad/s), so LISO could never finish its IMU "
            "warmup. Use a bag that starts with a few seconds at rest, or raise --stationary-gyro "
            "together with LISO's initialization.stationary_gyr_threshold."
        )

    q_base_imu = static_rotation(args.input, args.base_frame, imu_frame)
    period_of = np.full(
        len(acc), -1
    )  # index into q_world_imu per IMU sample, -1 = no orientation
    q_world_imu = []
    for k, (start, end, best) in enumerate(used):
        f_base = q_to_rot(q_base_imu) @ np.mean(
            acc[start:end], axis=0
        )  # specific force (points up) in base
        roll = math.atan2(f_base[1], f_base[2])
        pitch = math.atan2(-f_base[0], math.hypot(f_base[1], f_base[2]))
        q_world_imu.append(q_mul(q_from_rpy(roll, pitch, 0.0), q_base_imu))
        period_of[start:end] = k
        print(
            f"  rest {stamps[start] - stamps[0]:7.2f} s - {stamps[end - 1] - stamps[0]:7.2f} s: "
            f"{end - start} samples (best gyro RMS {best:.4f} rad/s) in {imu_frame}, "
            f"|acc| {np.linalg.norm(f_base):.3f} m/s^2, base roll {math.degrees(roll):+.2f} deg, "
            f"pitch {math.degrees(pitch):+.2f} deg"
        )
    if used[0][0] > 0:
        print(
            f"  WARNING: the first usable rest period starts {stamps[used[0][0]] - stamps[0]:.2f} s into the "
            "IMU stream; LISO stays in WARMING_UP until then"
        )

    # ---- Pass 2: write the output bag
    print(f"==> Pass 2: writing {args.output}")
    reader = open_reader(
        args.input, [args.scan_topic, args.imu_topic, "/tf_static", *args.copy]
    )
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=args.output, storage_id="mcap"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )

    present = set()
    for meta in reader.get_all_topics_and_types():
        if meta.name == args.scan_topic:
            kwargs = dict(
                name=cloud_topic,
                type="sensor_msgs/msg/PointCloud2",
                serialization_format="cdr",
                offered_qos_profiles=meta.offered_qos_profiles,
            )
            try:  # Jazzy's TopicMetadata takes an id; older distros do not
                cloud_meta = rosbag2_py.TopicMetadata(id=0, **kwargs)
            except TypeError:
                cloud_meta = rosbag2_py.TopicMetadata(**kwargs)
            writer.create_topic(cloud_meta)
        else:
            writer.create_topic(meta)
        present.add(meta.name)
    for topic in [args.scan_topic, args.imu_topic, "/tf_static"]:
        if topic not in present:
            sys.exit(f"input bag has no {topic}")

    counts, imu_seen, n_oriented, pts = {}, 0, 0, []
    while reader.has_next():
        topic, data, log_time = reader.read_next()
        if topic == args.scan_topic:
            cloud = scan_to_cloud(deserialize_message(data, LaserScan), args.heights)
            pts.append(cloud.width)
            topic, data = cloud_topic, serialize_message(cloud)
        elif topic == args.imu_topic:
            k = period_of[imu_seen] if imu_seen < len(period_of) else -1
            if k >= 0:
                msg = deserialize_message(data, Imu)
                o = msg.orientation
                o.x, o.y, o.z, o.w = q_world_imu[k]
                msg.orientation_covariance[0] = 0.0
                data = serialize_message(msg)
                n_oriented += 1
            imu_seen += 1
        writer.write(topic, data, log_time)
        counts[topic] = counts.get(topic, 0) + 1
    del writer

    for topic in sorted(counts):
        print(f"  {topic}: {counts[topic]} msgs")
    print(
        f"  {cloud_topic}: {np.mean(pts):.0f} points/scan (min {min(pts)}, max {max(pts)}), "
        f"{len(args.heights)} height layers {args.heights} m"
    )
    print(
        f"  {args.imu_topic}: orientation set on {n_oriented} of {imu_seen} samples in {len(used)} rest periods"
    )


if __name__ == "__main__":
    main()
