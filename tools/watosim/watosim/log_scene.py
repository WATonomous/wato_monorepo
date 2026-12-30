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
"""Extract posed, rectified RGB and asynchronous LiDAR pairs from a ROS 2 MCAP."""

from __future__ import annotations

import argparse
import inspect
import json
import sys
from bisect import bisect_left
from io import BytesIO
from pathlib import Path

import numpy as np
from mcap.exceptions import McapError
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
from PIL import Image

from .keyframes import _CLOUD, _ODOM, _records, _static
from .reconstruct import _intrinsics, _project_lidar, _read_array, _transform
from .sensor_log import stamp_ns
from .splats import _rotations


def _frame(name):
    name = name.lstrip("/")
    if not name:
        raise ValueError("Missing frame ID")
    return name


def _xyz(msg):
    """Extract named XYZ fields, respecting endianness, row padding and extra fields."""
    offsets, types = [], []
    for name in "xyz":
        fields = [f for f in msg.fields if f.name == name]
        if len(fields) != 1 or fields[0].datatype not in (7, 8) or fields[0].count != 1:
            raise ValueError(f"PointCloud2 needs a scalar float field {name}")
        offsets.append(fields[0].offset)
        types.append(
            (">" if msg.is_bigendian else "<") + ("f4" if fields[0].datatype == 7 else "f8")
        )
    if msg.row_step < msg.width * msg.point_step or len(msg.data) != msg.height * msg.row_step:
        raise ValueError("Invalid PointCloud2 layout")
    layout = np.dtype(
        {"names": list("xyz"), "formats": types, "offsets": offsets, "itemsize": msg.point_step}
    )
    rows = np.ndarray(
        (msg.height, msg.width),
        dtype=layout,
        buffer=bytes(msg.data),
        strides=(msg.row_step, msg.point_step),
    )
    xyz = np.stack([rows[k] for k in "xyz"], axis=-1).reshape(-1, 3)
    return xyz[np.isfinite(xyz).all(axis=1)]


def _mounts(source, body):
    """Resolve static transforms in either direction from the odometry child."""
    edges = {}
    for _, msg in _records(source, {"/tf_static": "tf2_msgs/msg/TFMessage"}):
        for edge in msg.transforms:
            a, b = _frame(edge.header.frame_id), _frame(edge.child_frame_id)
            transform = _static(edge)
            if (a, b) in edges and not np.allclose(edges[a, b], transform, atol=1e-5):
                raise ValueError(f"Changing static transform for {a} to {b}")
            edges[a, b] = transform
            edges[b, a] = np.linalg.inv(transform)
    found = {body: np.eye(4)}
    pending = [body]
    while pending:
        frame = pending.pop()
        for (a, b), transform in edges.items():
            if a != frame:
                continue
            value = found[a] @ transform
            if b not in found:
                found[b] = value
                pending.append(b)
            elif not np.allclose(found[b], value, atol=1e-5):
                raise ValueError("Inconsistent static TF graph")
    return found


def _odometry(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    wxyz = np.array([q.w, q.x, q.y, q.z])
    if not np.isfinite([p.x, p.y, p.z]).all() or not np.isclose(np.linalg.norm(wxyz), 1, atol=1e-3):
        raise ValueError("Invalid odometry position or orientation")
    return np.array([p.x, p.y, p.z]), wxyz / np.linalg.norm(wxyz)


def _pose_at(poses, stamps, ns, gap):
    i = bisect_left(stamps, ns)
    if i < len(stamps) and stamps[i] == ns:
        t, q = poses[ns]
    else:
        if not 0 < i < len(stamps):
            return None
        a, b = stamps[i - 1 : i + 1]
        if b - a > gap:
            return None
        t1, q1 = poses[a]
        t2, q2 = poses[b]
        u = (ns - a) / (b - a)
        t = (1 - u) * t1 + u * t2
        dot = q1 @ q2
        if dot < 0:
            q2 = -q2
        # Shortest-arc SLERP. _rotations normalizes its inputs.
        theta = np.arccos(min(1.0, abs(dot)))
        if theta < 1e-5:
            q = (1 - u) * q1 + u * q2
        else:
            q = np.sin((1 - u) * theta) * q1 + np.sin(u * theta) * q2
    matrix = np.eye(4)
    matrix[:3, :3] = _rotations(q[None])[0]
    matrix[:3, 3] = t
    return matrix


def _rectified(info):
    # P already describes the rectified stream. D applies to the raw image.
    p = np.reshape(info.p, (3, 4))
    if (
        np.any(p[:, 3])
        or info.binning_x > 1
        or info.binning_y > 1
        or info.roi.x_offset
        or info.roi.y_offset
    ):
        raise ValueError("Expected full-size monocular rectified CameraInfo")
    unrectify = np.eye(4)
    unrectify[:3, :3] = np.reshape(info.r, (3, 3)).T
    return _intrinsics(p[:, :3]), _transform(unrectify)


def _window(source, topics, start, duration, pad):
    with Path(source).open("rb") as stream:
        reader = make_reader(stream, decoder_factories=[DecoderFactory()], validate_crcs=True)
        if reader.get_header().profile != "ros2":
            raise ValueError("Expected ROS 2 MCAP")
        summary = reader.get_summary()
        first = (
            summary.statistics.message_start_time
            if summary and summary.statistics
            else next(reader.iter_messages())[2].log_time
        )
        lo = first + round(start * 1e9)
        hi = lo + round(duration * 1e9)
        # Older mcap versions use start_time/end_time instead of the inclusive/exclusive API.
        bounds = {"starting_at": max(0, lo - pad), "ending_before": hi + pad}
        if "starting_at" not in inspect.signature(reader.iter_decoded_messages).parameters:
            bounds = {"start_time": max(0, lo - pad), "end_time": hi + pad}
        for row in reader.iter_decoded_messages(topics=topics, **bounds):
            topic = row.channel.topic
            if row.schema is None or row.schema.name != topics[topic]:
                raise ValueError(f"Unexpected ROS type on {topic}")
            yield topic, row.decoded_message, lo <= row.message.log_time < hi


def _nearest(times, ns):
    i = bisect_left(times, ns)
    return min(times[max(0, i - 1) : i + 1], key=lambda t: abs(t - ns))


def _default_odometry(source):
    # High-rate odometry can bracket both capture times even when the SLAM
    # stream republishes the same timestamp for several hundred milliseconds.
    high_rate = "/world_modeling/transform/odometry"
    with Path(source).open("rb") as stream:
        summary = make_reader(stream).get_summary()
        if summary and summary.statistics:
            counts = summary.statistics.channel_message_counts
            if any(c.topic == high_rate and counts.get(c.id) for c in summary.channels.values()):
                return high_rate
    return _ODOM


def extract(
    source: str | Path,
    directory: str | Path,
    *,
    camera="camera_pano_nn",
    lidar=_CLOUD,
    odometry=None,
    start=0.0,
    duration=4.0,
    stride=1,
    skew_ms=45.0,
    gap_ms=350.0,
    calibration=None,
    mask=None,
) -> Path:
    """Pair a short log-time window by capture stamps and compensate for ego motion."""
    if (
        not np.isfinite([start, duration, skew_ms, gap_ms]).all()
        or min(start, skew_ms) < 0
        or min(duration, gap_ms) <= 0
        or stride < 1
    ):
        raise ValueError("Invalid start, duration, stride or timing tolerance")
    camera = camera.strip("/")
    odometry = odometry or _default_odometry(source)
    image_topic = f"/{camera}/image_rect_compressed"
    info_topic = f"/{camera}/camera_info"
    topics = {
        image_topic: "sensor_msgs/msg/CompressedImage",
        info_topic: "sensor_msgs/msg/CameraInfo",
        odometry: "nav_msgs/msg/Odometry",
    }
    gap = round(gap_ms * 1e6)
    skew = round(skew_ms * 1e6)
    pad = max(1_000_000_000, gap + skew)
    images, infos, poses = {}, {}, {}
    odom_frames, cameras = set(), set()
    for topic, msg, inside in _window(source, topics, start, duration, pad):
        ns = stamp_ns(msg)
        if topic == odometry:
            odom_frames.add((_frame(msg.header.frame_id), _frame(msg.child_frame_id)))
            poses[ns] = _odometry(msg)
        elif topic == info_topic:
            infos[ns] = msg
            cameras.add(_frame(msg.header.frame_id))
        elif inside:
            if ns in images:
                raise ValueError("Duplicate image capture stamps")
            cameras.add(_frame(msg.header.frame_id))
            images[ns] = bytes(msg.data)
    if not (infos and images and poses):
        raise ValueError(
            f"Need {image_topic}, {info_topic} and {odometry} within the selected window"
        )
    if len(odom_frames) != 1 or len(cameras) != 1:
        raise ValueError("Changing odometry or mismatched camera frame IDs")
    world, body = odom_frames.pop()
    camera_frame = cameras.pop()
    if calibration:
        spec = json.loads(Path(calibration).read_text())
        if (spec["body_frame"], spec["camera_frame"]) != (body, camera_frame):
            raise ValueError("Calibration ID mismatch")
        mounts = {
            camera_frame: _transform(spec["T_body_from_camera"]),
            spec["lidar_frame"]: _transform(spec["T_body_from_lidar"]),
        }
    else:
        mounts = _mounts(source, body)
    if camera_frame not in mounts:
        raise ValueError(
            f"No static transform from {body} to optical frame {camera_frame}. Supply calibration JSON."
        )
    times = sorted(images)[::stride]
    info_times, odom_times = sorted(infos), sorted(poses)
    clouds = {}
    lidar_frame = None
    for _, msg, _ in _window(source, {lidar: "sensor_msgs/msg/PointCloud2"}, start, duration, pad):
        scan_ns = stamp_ns(msg)
        ns = _nearest(times, scan_ns)
        if (
            abs(ns - scan_ns) > skew
            or ns in clouds
            and abs(ns - clouds[ns][0]) <= abs(ns - scan_ns)
        ):
            continue
        frame = _frame(msg.header.frame_id)
        if lidar_frame is not None and frame != lidar_frame:
            raise ValueError("Changing LiDAR frame IDs")
        lidar_frame = frame
        if frame not in mounts:
            raise ValueError(
                f"No static transform from {body} to {frame}. Supply calibration JSON."
            )
        pose = _pose_at(poses, odom_times, scan_ns, gap)
        if pose is not None:
            clouds[ns] = scan_ns, _xyz(msg), pose @ mounts[frame]

    out = Path(directory)
    out.mkdir(parents=True, exist_ok=True)
    records = []
    for ns in times:
        pose = _pose_at(poses, odom_times, ns, gap)
        if pose is None or ns not in clouds:
            continue
        info_ns = _nearest(info_times, ns)
        info = infos[info_ns]
        k, unrectify = _rectified(info)
        world_camera = pose @ mounts[camera_frame] @ unrectify
        scan_ns, xyz, world_lidar = clouds[ns]
        transform = np.linalg.inv(world_camera) @ world_lidar
        with Image.open(BytesIO(images[ns])) as image:
            if image.size != (info.width, info.height) or image.format not in ("JPEG", "PNG"):
                raise ValueError(f"Unexpected compressed image size or format at {ns}")
            projected, u, v = _project_lidar(xyz, transform, k, info.height, info.width)
            if not len(u):
                continue
            rgb = f"rgb-{ns}." + ("jpg" if image.format == "JPEG" else "png")
            if not records:
                # Inspect alignment before training. Red is near, blue is far.
                preview = np.array(image.convert("RGB"))
                weight = np.clip(projected[:, 2] / 40, 0, 1)
                preview[v, u] = np.column_stack(
                    (255 * (1 - weight), 255 * np.sin(np.pi * weight), 255 * weight)
                )
                Image.fromarray(preview).save(out / "projection.png")
            else:
                image.verify()
        cloud = f"xyz-{scan_ns}.npy"
        (out / rgb).write_bytes(images[ns])
        np.save(out / cloud, xyz)
        records.append(
            {
                "rgb": rgb,
                "lidar": cloud,
                "time_ns": ns,
                "camera_info_ns": info_ns,
                "lidar_ns": scan_ns,
                "projected_pixels": len(u),
                "K": k.tolist(),
                "T_world_from_camera": world_camera.tolist(),
                "T_world_from_body": pose.tolist(),
                "T_camera_from_lidar": transform.tolist(),
            }
        )
        if mask:
            src = Path(mask)
            shared = not src.is_dir()
            values = _read_array(src if shared else src / f"{ns}.png")
            if values.shape != (info.height, info.width):
                raise ValueError(f"Invalid exclusion mask shape at {ns}")
            name = "exclude.npy" if shared else f"exclude-{ns}.npy"
            if not shared or len(records) == 1:
                np.save(out / name, values != 0)
            records[-1]["mask"] = name
    if not records:
        raise ValueError(
            "No projected pairs. Check capture skew, odometry support and optical transforms."
        )
    skews = [abs(f["time_ns"] - f["lidar_ns"]) / 1e6 for f in records]
    result = {
        "odometry_topic": odometry,
        "lidar_topic": lidar,
        "image_topic": image_topic,
        "mount_source": "calibration" if calibration else "/tf_static",
        "median_skew_ms": float(np.median(skews)),
        "max_skew_ms": max(skews),
        "world_frame": world,
        "body_frame": body,
        "camera_frame": camera_frame,
        "lidar_frame": lidar_frame,
        "selected_images": len(times),
        "frames": records,
    }
    path = out / "manifest.json"
    path.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--camera", default="camera_pano_nn", help="Rectified camera namespace")
    parser.add_argument("--lidar", default=_CLOUD)
    parser.add_argument("--odometry", help="Override automatic WATO odometry topic selection")
    parser.add_argument("--start", type=float, default=0.0, help="Seconds after MCAP start")
    parser.add_argument("--duration", type=float, default=4.0)
    parser.add_argument("--stride", type=int, default=1)
    parser.add_argument("--skew-ms", type=float, default=45.0)
    parser.add_argument("--gap-ms", type=float, default=350.0)
    parser.add_argument("--calibration", type=Path, help="Override /tf_static with surveyed mounts")
    parser.add_argument(
        "--mask", type=Path, help="Exclusion PNG or NPY, or folder of <image_ns>.png masks"
    )
    try:
        path = extract(**vars(parser.parse_args()))
        spec = json.loads(path.read_text())
        print(f"{path} ({len(spec['frames'])}/{spec['selected_images']} paired)")
        print(
            f"{spec['odometry_topic']} in {spec['world_frame']} · median skew {spec['median_skew_ms']:.2f} ms · max {spec['max_skew_ms']:.2f} ms"
        )
        print(
            "Inspect projection.png and check moving-object exclusion masks before training.",
            file=sys.stderr,
        )
    except (ValueError, KeyError, OSError, McapError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
