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
"""Make an eidos input bag from a boat bag (Hesai lidar, Pixhawk IMU and GPS).

The input is only read. The output holds:
  <lidar topic>_filtered  PointCloud2 (x, y, z, intensity) per scan, without invalid points and without
                          points closer than --min-range (the boat itself).
  <imu topic>             Unchanged except orientation_covariance: the Pixhawk publishes a valid ENU
                          orientation but flags it as unusable (-1). It is set to --orientation-var, so that
                          LISO, gps_factor and eidos_transform use it.
  /tf_static              One message with the bag's /tf_static and the sensor mounts that the boat
                          publishes on /tf. /tf itself is not copied, because eidos_transform publishes it.
  --copy topics           Copied as they are.

The script fails when the IMU never rests long enough for LISO's warmup.

Example: boat_bag_to_eidos.py input_bag output_bag --min-range 3.0
"""

import argparse
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Imu, PointCloud2, PointField
from tf2_msgs.msg import TFMessage

PF_DTYPES = {
    PointField.INT8: "i1",
    PointField.UINT8: "u1",
    PointField.INT16: "<i2",
    PointField.UINT16: "<u2",
    PointField.INT32: "<i4",
    PointField.UINT32: "<u4",
    PointField.FLOAT32: "<f4",
    PointField.FLOAT64: "<f8",
}


def open_reader(uri, topics=None):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=uri, storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    if topics:
        reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    return reader


def topic_meta(name, type_name, qos):
    kwargs = dict(
        name=name, type=type_name, serialization_format="cdr", offered_qos_profiles=qos
    )
    try:  # Jazzy's TopicMetadata takes an id; older distros do not
        return rosbag2_py.TopicMetadata(id=0, **kwargs)
    except TypeError:
        return rosbag2_py.TopicMetadata(**kwargs)


def filter_cloud(msg, min_range):
    dtype = np.dtype(
        {
            "names": [f.name for f in msg.fields],
            "formats": [PF_DTYPES[f.datatype] for f in msg.fields],
            "offsets": [f.offset for f in msg.fields],
            "itemsize": msg.point_step,
        }
    )
    pts = np.frombuffer(bytes(msg.data), dtype=dtype, count=msg.width * msg.height)
    x, y, z = (pts[k].astype(np.float32) for k in "xyz")
    r2 = x * x + y * y + z * z
    keep = np.isfinite(r2) & (r2 >= min_range * min_range)
    out = np.zeros(
        int(keep.sum()),
        dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4")],
    )
    out["x"], out["y"], out["z"] = x[keep], y[keep], z[keep]
    if "intensity" in pts.dtype.names:
        out["intensity"] = pts["intensity"][keep].astype(np.float32)

    cloud = PointCloud2()
    cloud.header = msg.header
    cloud.height, cloud.width = 1, out.shape[0]
    cloud.fields = [
        PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i, n in enumerate(("x", "y", "z", "intensity"))
    ]
    cloud.is_bigendian = False
    cloud.point_step, cloud.row_step = 16, 16 * cloud.width
    cloud.is_dense = True
    cloud.data = out.tobytes()
    return cloud, msg.width * msg.height


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("input", help="boat bag (.mcap file or bag directory)")
    ap.add_argument("output", help="bag directory to create")
    ap.add_argument(
        "--lidar-topic",
        default="/sensors/lidar/points",
        help="PointCloud2 topic (default: %(default)s)",
    )
    ap.add_argument(
        "--imu-topic", default="/boat/imu", help="Imu topic (default: %(default)s)"
    )
    ap.add_argument(
        "--min-range",
        type=float,
        default=3.0,
        help="drop points closer than this, in m (default: %(default)s)",
    )
    ap.add_argument(
        "--orientation-var",
        type=float,
        default=1e-4,
        help="orientation variance to write, in rad^2 (default: %(default)s)",
    )
    ap.add_argument(
        "--stationary-gyro",
        type=float,
        default=0.02,
        help="gyro RMS below which the IMU is at rest, in rad/s; use LISO's stationary_gyr_threshold (default: %(default)s)",
    )
    ap.add_argument(
        "--warmup-samples",
        type=int,
        default=200,
        help="samples in the rest window; use LISO's initialization.warmup_samples (default: %(default)s)",
    )
    unflag_mode = ap.add_mutually_exclusive_group()
    unflag_mode.add_argument(
        "--unflag-warmup-only",
        action="store_true",
        help="mark the orientation usable only in the first rest window and the --warmup-samples after it (gps_factor then needs trust_flagged_orientation)",
    )
    unflag_mode.add_argument(
        "--unflag-all",
        action="store_true",
        help="mark the orientation of every sample usable (this is the default)",
    )
    ap.add_argument(
        "--copy",
        nargs="*",
        default=["/boat/position", "/boat/velocity", "/boat/heading"],
        help="topics to copy (default: %(default)s)",
    )
    ap.add_argument(
        "--rig-root",
        default="base_link",
        help="frame the sensor mounts on /tf hang from (default: %(default)s)",
    )
    args = ap.parse_args()
    out_lidar = args.lidar_topic.rstrip("/") + "_filtered"

    # ---- Pass 1: static transforms (bag /tf_static + rig extrinsics published on /tf), stop early
    print("==> Pass 1: static transforms")
    reader = open_reader(args.input, ["/tf", "/tf_static"])
    edges, first_log_time, n = {}, None, 0
    while reader.has_next():
        topic, data, log_time = reader.read_next()
        first_log_time = first_log_time or log_time
        for tf in deserialize_message(data, TFMessage).transforms:
            key = (tf.header.frame_id, tf.child_frame_id)
            if topic == "/tf_static" or key not in edges:
                edges.setdefault(key, tf)
        n += 1
        if n > 2000 and any(p == args.rig_root for p, _ in edges):
            break
    del reader
    # Keep edges reachable from the rig root plus the bag's own static ones
    static = TFMessage(transforms=list(edges.values()))
    for (p, c), tf in sorted(edges.items()):
        t = tf.transform
        print(
            f"  {p} -> {c}: xyz=({t.translation.x:.3f},{t.translation.y:.3f},{t.translation.z:.3f}) "
            f"q=({t.rotation.x:.3f},{t.rotation.y:.3f},{t.rotation.z:.3f},{t.rotation.w:.3f})"
        )
    if not any(p == args.rig_root for p, _ in edges):
        sys.exit(f"no /tf edges from {args.rig_root} found")

    # ---- Pass 1b: the first warmup window (gyro RMS under the threshold, as LISO tests it). Without one
    # LISO never finishes its warmup. With --unflag-warmup-only that window and the same number of
    # samples after it are the only ones whose orientation is un-flagged.
    unflag = (
        None  # (first, last) IMU sample index, inclusive; None = every sample (default)
    )
    still = None  # first warmup window + n samples, as (first, last) IMU sample index
    n = max(args.warmup_samples, 1)
    reader = open_reader(args.input, [args.imu_topic])
    window, sq_sum, best, i = [], 0.0, np.inf, 0
    while reader.has_next():
        w = deserialize_message(reader.read_next()[1], Imu).angular_velocity
        window.append(w.x * w.x + w.y * w.y + w.z * w.z)
        sq_sum += window[-1]
        if len(window) > n:
            sq_sum -= window.pop(0)
        if len(window) == n:
            best = min(best, np.sqrt(max(sq_sum, 0.0) / n))
            if best < args.stationary_gyro:
                still = (i - n + 1, i + n)
                break
        i += 1
    del reader
    msg = (
        f"no {n} IMU samples with a gyro RMS under {args.stationary_gyro} rad/s (lowest: {best:.4f} "
        "rad/s), so eidos could never finish its IMU warmup. Raise --stationary-gyro together with LISO's "
        "stationary_gyr_threshold."
    )
    if args.unflag_warmup_only:
        if still is None:
            sys.exit(msg)
        unflag = still
        print(
            f"  orientation un-flagged on IMU samples {unflag[0]}-{unflag[1]} (first warmup window + {n})"
        )
    elif still is None:
        print(f"  WARNING: {msg}")
    else:
        print(
            f"  first warmup window starts at IMU sample {still[0]}; orientation un-flagged on every sample"
        )

    # ---- Pass 2: write the output bag
    print(f"==> Pass 2: writing {args.output}")
    reader = open_reader(
        args.input, [args.lidar_topic, args.imu_topic, "/tf_static", *args.copy]
    )
    metas = {m.name: m for m in reader.get_all_topics_and_types()}
    for t in (args.lidar_topic, args.imu_topic):
        if t not in metas:
            sys.exit(f"input bag has no {t}")
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=args.output, storage_id="mcap"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    writer.create_topic(
        topic_meta(
            out_lidar,
            "sensor_msgs/msg/PointCloud2",
            metas[args.lidar_topic].offered_qos_profiles,
        )
    )
    writer.create_topic(metas[args.imu_topic])
    static_qos = (
        metas["/tf_static"].offered_qos_profiles if "/tf_static" in metas else []
    )
    writer.create_topic(topic_meta("/tf_static", "tf2_msgs/msg/TFMessage", static_qos))
    for t in args.copy:
        if t in metas:
            writer.create_topic(metas[t])
    for tf in static.transforms:
        tf.header.stamp.sec, tf.header.stamp.nanosec = divmod(
            first_log_time, 1_000_000_000
        )
    writer.write("/tf_static", serialize_message(static), first_log_time)

    counts, kept, raw, imu_seen, n_unflagged = {}, [], [], 0, 0
    while reader.has_next():
        topic, data, log_time = reader.read_next()
        if topic == "/tf_static":
            continue  # already merged into the single message above
        if topic == args.lidar_topic:
            cloud, n_raw = filter_cloud(
                deserialize_message(data, PointCloud2), args.min_range
            )
            kept.append(cloud.width)
            raw.append(n_raw)
            topic, data = out_lidar, serialize_message(cloud)
            if len(kept) % 500 == 0:
                print(
                    f"  {len(kept)} scans, last kept {cloud.width} of {n_raw} points",
                    flush=True,
                )
        elif topic == args.imu_topic:
            if unflag is None or unflag[0] <= imu_seen <= unflag[1]:
                msg = deserialize_message(data, Imu)
                if msg.orientation_covariance[0] < 0:
                    msg.orientation_covariance = [
                        args.orientation_var,
                        0.0,
                        0.0,
                        0.0,
                        args.orientation_var,
                        0.0,
                        0.0,
                        0.0,
                        args.orientation_var,
                    ]
                    n_unflagged += 1
                data = serialize_message(msg)
            imu_seen += 1
        writer.write(topic, data, log_time)
        counts[topic] = counts.get(topic, 0) + 1
    del writer

    for topic in sorted(counts):
        print(f"  {topic}: {counts[topic]} msgs")
    print(
        f"  {out_lidar}: kept {np.mean(kept):.0f} points/scan on average (min {min(kept)}, max {max(kept)}) "
        f"of {np.mean(raw):.0f} raw (incl. invalid); min range {args.min_range} m"
    )
    print("  /tf_static: 1 msg with", len(static.transforms), "transforms")
    print(
        f"  {args.imu_topic}: orientation un-flagged on {n_unflagged} of {imu_seen} samples"
    )


if __name__ == "__main__":
    main()
