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
"""Add a 3D point cloud from a depth camera to an F1TENTH bag made by laserscan_bag_to_eidos.py.

Both inputs are only read. The output holds everything of the second bag plus <out topic>: one PointCloud2
(x, y, z, rgb) per depth image, in the depth camera's optical frame, with the image's stamp.

Per image: drop invalid pixels, the bottom rows and pixels on depth edges; correct a constant disparity
error c with z = z_raw / (1 + c * z_raw); back-project with the CameraInfo; keep every --stride-th pixel
within the range limits; take the colour from the colour camera (grey where it does not see the point;
eidos ignores colour).

Needs OpenCV, and laserscan_bag_to_eidos.py in the same directory.

Example: depth_bag_to_eidos.py original_bag eidos_input_bag output_bag --max-range 5.0
"""

import argparse
import gzip
import struct
import sys

import cv2
import numpy as np
import rosbag2_py
from laserscan_bag_to_eidos import open_reader, q_to_rot
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import CameraInfo, CompressedImage, PointCloud2, PointField
from tf2_msgs.msg import TFMessage


def decode_depth(msg):
    """zstd_image_transport container: height, width (u32), bigendian (u8), step, encoding length (u32), ..."""
    b = bytes(msg.data)
    h, w, big_endian, step, n = struct.unpack_from("<IIBII", b, 0)
    encoding, payload = b[17 : 17 + n].decode(), b[17 + n :]
    if encoding != "16UC1" or big_endian or step != 2 * w:
        sys.exit(
            f"unsupported depth image: {encoding}, bigendian={big_endian}, step={step}"
        )
    if payload[:2] == b"\x1f\x8b":
        raw = gzip.decompress(payload)
    elif payload[:4] == b"\x28\xb5\x2f\xfd":
        import zstandard

        raw = zstandard.ZstdDecompressor().decompressobj().decompress(payload)
    else:
        sys.exit(f"unknown depth compression, magic {payload[:4].hex()}")
    return np.frombuffer(raw, "<u2").reshape(h, w)


def static_transforms(bag):
    reader, edges = open_reader(bag, ["/tf_static"]), {}
    while reader.has_next():
        for tf in deserialize_message(reader.read_next()[1], TFMessage).transforms:
            t, r = tf.transform.translation, tf.transform.rotation
            edges[tf.child_frame_id] = (
                tf.header.frame_id,
                q_to_rot((r.x, r.y, r.z, r.w)),
                np.array([t.x, t.y, t.z]),
            )
    return edges


def to_root(edges, frame):
    R, t = np.eye(3), np.zeros(3)
    while frame in edges:
        frame, Re, te = edges[frame]
        R, t = Re @ R, Re @ t + te
    return frame, R, t


def make_cloud(depth_msg, color, K_d, K_c, R_cd, t_cd, args):
    z = decode_depth(depth_msg).astype(np.float32) * 1e-3
    valid = z > 0
    z = z / (1.0 + args.disparity_offset * z)
    if args.bottom_rows:
        valid[-args.bottom_rows :] = False
    # Depth edges: compare with the 5x5 neighbourhood (invalid pixels count as no information)
    far = np.where(valid, z, 0).astype(np.float32)
    near = np.where(valid, z, 1e3).astype(np.float32)
    k = np.ones((5, 5), np.uint8)
    valid &= (cv2.dilate(far, k) - cv2.erode(near, k)) < args.edge_ratio * z

    s = args.stride
    v, u = np.mgrid[s // 2 : z.shape[0] : s, s // 2 : z.shape[1] : s]
    keep = valid[v, u]
    u, v = u[keep], v[keep]
    z = z[v, u]
    pts = np.stack(
        [(u - K_d[0, 2]) * z / K_d[0, 0], (v - K_d[1, 2]) * z / K_d[1, 1], z], 1
    )
    rng = np.linalg.norm(pts, axis=1)
    pts = pts[(rng >= args.min_range) & (rng <= args.max_range)]

    rgb = np.full(len(pts), 0x808080, np.uint32)
    if color is not None and len(pts):
        q = pts @ R_cd.T + t_cd
        with np.errstate(divide="ignore", invalid="ignore"):
            uc = q[:, 0] / q[:, 2] * K_c[0, 0] + K_c[0, 2]
            vc = q[:, 1] / q[:, 2] * K_c[1, 1] + K_c[1, 2]
        inside = (
            (q[:, 2] > 0.05)
            & (uc >= 0)
            & (uc < color.shape[1] - 1)
            & (vc >= 0)
            & (vc < color.shape[0] - 1)
        )
        c = color[
            vc[inside].round().astype(int), uc[inside].round().astype(int)
        ].astype(np.uint32)  # BGR
        rgb[inside] = (c[:, 2] << 16) | (c[:, 1] << 8) | c[:, 0]
        colored = float(inside.mean())
    else:
        colored = 0.0

    out = np.zeros(
        len(pts), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")]
    )
    out["x"], out["y"], out["z"], out["rgb"] = pts[:, 0], pts[:, 1], pts[:, 2], rgb
    cloud = PointCloud2()
    cloud.header = depth_msg.header
    cloud.height, cloud.width = 1, len(pts)
    cloud.fields = [
        PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i, n in enumerate(("x", "y", "z", "rgb"))
    ]
    cloud.is_bigendian = False
    cloud.point_step, cloud.row_step = 16, 16 * len(pts)
    cloud.is_dense = True
    cloud.data = out.tobytes()
    return cloud, colored


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("original", help="bag with the camera topics")
    ap.add_argument("eidos_input", help="bag made by laserscan_bag_to_eidos.py")
    ap.add_argument("output", help="bag directory to create")
    ap.add_argument(
        "--depth-topic",
        default="/camera/camera/depth/image_rect_raw/zstd",
        help="compressed depth image topic (default: %(default)s)",
    )
    ap.add_argument(
        "--depth-info",
        default="/camera/camera/depth/camera_info",
        help="depth CameraInfo topic (default: %(default)s)",
    )
    ap.add_argument(
        "--color-topic",
        default="/camera/camera/color/image_raw/compressed",
        help="compressed color image topic (default: %(default)s)",
    )
    ap.add_argument(
        "--color-info",
        default="/camera/camera/color/camera_info",
        help="color CameraInfo topic (default: %(default)s)",
    )
    ap.add_argument(
        "--out-topic",
        default="/camera/points",
        help="topic of the new cloud (default: %(default)s)",
    )
    ap.add_argument(
        "--disparity-offset",
        type=float,
        default=0.0397,
        help="disparity error c of the depth camera, in 1/m; 0 = raw depth. The default was fitted to one camera (default: %(default)s)",
    )
    ap.add_argument(
        "--min-range",
        type=float,
        default=0.3,
        help="drop points closer than this, in m (default: %(default)s)",
    )
    ap.add_argument(
        "--max-range",
        type=float,
        default=5.0,
        help="drop points farther than this, in m (default: %(default)s)",
    )
    ap.add_argument(
        "--stride",
        type=int,
        default=4,
        help="keep every n-th pixel in both directions (default: %(default)s)",
    )
    ap.add_argument(
        "--edge-ratio",
        type=float,
        default=0.10,
        help="largest depth spread around a pixel, as a share of its depth (default: %(default)s)",
    )
    ap.add_argument(
        "--bottom-rows",
        type=int,
        default=60,
        help="image rows to drop at the bottom (the car itself) (default: %(default)s)",
    )
    ap.add_argument(
        "--color-tolerance",
        type=float,
        default=0.02,
        help="largest time between depth and color image, in s; else the cloud is grey (default: %(default)s)",
    )
    args = ap.parse_args()

    # ---- Pass 1: calibration and color image stamps
    reader = open_reader(args.original, [args.depth_info, args.color_info])
    info = {}
    while reader.has_next() and len(info) < 2:
        topic, data, _ = reader.read_next()
        info.setdefault(topic, deserialize_message(data, CameraInfo))
    K_d = np.array(info[args.depth_info].k).reshape(3, 3)
    K_c = np.array(info[args.color_info].k).reshape(3, 3)
    for t, i in info.items():
        if any(i.d):
            sys.exit(f"{t} has lens distortion, which this script does not model")
    edges = static_transforms(args.original)
    d_frame, c_frame = (
        info[args.depth_info].header.frame_id,
        info[args.color_info].header.frame_id,
    )
    root_d, R_d, t_d = to_root(edges, d_frame)
    root_c, R_c, t_c = to_root(edges, c_frame)
    if root_d != root_c:
        sys.exit(f"no /tf_static chain between {d_frame} and {c_frame}")
    R_cd, t_cd = R_c.T @ R_d, R_c.T @ (t_d - t_c)
    print(
        f"==> {d_frame} -> {c_frame}: t = {np.round(t_cd, 4)}; depth correction c = {args.disparity_offset} 1/m"
    )

    reader, color = open_reader(args.original, [args.color_topic]), []
    while reader.has_next():
        m = deserialize_message(reader.read_next()[1], CompressedImage)
        color.append(
            (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, bytes(m.data))
        )
    color.sort(key=lambda c: c[0])
    color_t = np.array([c[0] for c in color])

    # ---- Pass 2: merge the eidos input bag and the new cloud, in log-time order
    base = open_reader(args.eidos_input)
    depth = open_reader(args.original, [args.depth_topic])
    metas = {m.name: m for m in base.get_all_topics_and_types()}
    qos = next(
        (
            m.offered_qos_profiles
            for m in depth.get_all_topics_and_types()
            if m.name == args.depth_topic
        ),
        None,
    )
    if qos is None or not depth.has_next():
        sys.exit(f"original bag has no {args.depth_topic}")
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=args.output, storage_id="mcap"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    written, counts, npts, colored, unmatched = set(), {}, [], [], 0

    def write(topic, data, log_time):
        if topic not in written:
            if topic == args.out_topic:
                kwargs = dict(
                    name=topic,
                    type="sensor_msgs/msg/PointCloud2",
                    serialization_format="cdr",
                    offered_qos_profiles=qos,
                )
                try:  # Jazzy's TopicMetadata takes an id; older distros do not
                    writer.create_topic(rosbag2_py.TopicMetadata(id=0, **kwargs))
                except TypeError:
                    writer.create_topic(rosbag2_py.TopicMetadata(**kwargs))
            else:
                writer.create_topic(metas[topic])
            written.add(topic)
        writer.write(topic, data, log_time)
        counts[topic] = counts.get(topic, 0) + 1

    nxt_b = base.read_next() if base.has_next() else None
    nxt_d = depth.read_next()
    while nxt_b or nxt_d:
        if nxt_d is None or (nxt_b and nxt_b[2] <= nxt_d[2]):
            write(*nxt_b)
            nxt_b = base.read_next() if base.has_next() else None
            continue
        msg = deserialize_message(nxt_d[1], CompressedImage)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        i = int(np.argmin(np.abs(color_t - t)))
        img = None
        if abs(color_t[i] - t) <= args.color_tolerance:
            img = cv2.imdecode(np.frombuffer(color[i][1], np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            unmatched += 1
        cloud, frac = make_cloud(msg, img, K_d, K_c, R_cd, t_cd, args)
        npts.append(cloud.width)
        colored.append(frac)
        write(args.out_topic, serialize_message(cloud), nxt_d[2])
        nxt_d = depth.read_next() if depth.has_next() else None
        if len(npts) % 400 == 0:
            print(
                f"  {len(npts)} depth frames, last cloud {cloud.width} points",
                flush=True,
            )
    writer.close()

    for topic in sorted(counts):
        print(f"  {topic}: {counts[topic]} msgs")
    print(
        f"  {args.out_topic}: {np.mean(npts):.0f} points/cloud (min {min(npts)}, p5 {np.percentile(npts, 5):.0f}, "
        f"max {max(npts)}), {100 * np.mean(colored):.0f}% colored, {unmatched} clouds without a color image"
    )


if __name__ == "__main__":
    main()
