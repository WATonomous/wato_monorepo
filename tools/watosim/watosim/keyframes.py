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
"""Extract synchronized camera, roof scan and estimated pose samples from WATOSim ROS 2 MCAP."""

from __future__ import annotations

import argparse
import json
import sys
from io import BytesIO
from math import cos, sin
from pathlib import Path

import numpy as np
from mcap.exceptions import McapError
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
from PIL import Image

from .reconstruct import _intrinsics, reconstruct
from .ros import CAMERAS
from .sensor_log import decode_pose, decode_scan, stamp_ns
from .splats import _rotations

_ODOM = "/world_modeling/slam/odometry"
_CLOUD = "/lidar_cc/velodyne_points"


def _static(entry):
    q = entry.transform.rotation
    t = entry.transform.translation
    quat = np.array([[q.w, q.x, q.y, q.z]])
    if (
        not np.isclose(np.linalg.norm(quat), 1.0, atol=1e-5)
        or not np.isfinite([t.x, t.y, t.z]).all()
    ):
        raise ValueError("Invalid /tf_static translation or rotation")
    T = np.eye(4)
    T[:3, :3] = _rotations(quat)[0]
    T[:3, 3] = (t.x, t.y, t.z)
    return T


def _pose(msg):
    p = decode_pose(msg)
    if not np.isfinite([p.x, p.y, p.yaw]).all() or not np.isclose(msg.pose.pose.position.z, 0.0):
        raise ValueError("Expected finite planar odometry")
    c, s = cos(p.yaw), sin(p.yaw)
    return np.array([[c, -s, 0, p.x], [s, c, 0, p.y], [0, 0, 1, 0], [0, 0, 0, 1]])


def _records(source, topics):
    with Path(source).open("rb") as f:
        reader = make_reader(f, decoder_factories=[DecoderFactory()], validate_crcs=True)
        if reader.get_header().profile != "ros2":
            raise ValueError("Expected a ROS 2 MCAP profile")
        for row in reader.iter_decoded_messages(topics=topics):
            name = row.channel.topic
            if row.schema is None or row.schema.name != topics[name]:
                raise ValueError(f"Wrong ROS message type on {name}")
            yield name, row.decoded_message


def extract(source: str | Path, directory: str | Path, view="front", stride=1) -> Path:
    """Write manifest and paired files. Use capture stamp even when log time differs."""
    if view not in CAMERAS or not isinstance(stride, int) or stride < 1:
        raise ValueError("Expected a known camera and positive integer stride")
    camera = CAMERAS[view]
    info_topic = f"/{camera}/camera_info"
    image_topic = f"/{camera}/image_rect_compressed"
    topics = {
        "/tf_static": "tf2_msgs/msg/TFMessage",
        _ODOM: "nav_msgs/msg/Odometry",
        info_topic: "sensor_msgs/msg/CameraInfo",
        image_topic: "sensor_msgs/msg/CompressedImage",
    }
    poses, infos, images, static = {}, {}, {}, {}
    # Index the smaller streams first. Point clouds are processed one at a time.
    for topic, msg in _records(source, topics):
        if topic == "/tf_static":
            for edge in msg.transforms:
                key = (edge.header.frame_id, edge.child_frame_id)
                transform = _static(edge)
                if key in static and not np.allclose(static[key], transform):
                    raise ValueError(f"Inconsistent /tf_static edge {key}")
                static[key] = transform
            continue
        ns = stamp_ns(msg)
        if topic != _ODOM and msg.header.frame_id != camera:
            raise ValueError(f"Camera frame mismatch on {topic}")
        store = {_ODOM: poses, info_topic: infos, image_topic: images}[topic]
        if ns in store:
            raise ValueError(f"Duplicate stamp {ns} on {topic}")
        if topic == _ODOM:
            poses[ns] = _pose(msg)
        elif topic == info_topic:
            if np.any(msg.d) or not np.allclose(np.reshape(msg.r, (3, 3)), np.eye(3)):
                raise ValueError("Expected WATOSim undistorted camera images")
            infos[ns] = ((msg.width, msg.height), _intrinsics(np.reshape(msg.k, (3, 3))).tolist())
        else:
            images[ns] = bytes(msg.data)
    if not images or not infos or not poses:
        raise ValueError(f"Need {camera} images and camera_info plus {_ODOM}")
    try:
        body_camera = static["base_link", camera]
        footprint_camera = static["base_footprint", "base_link"] @ body_camera
        camera_lidar = np.linalg.inv(body_camera) @ static["base_link", "lidar_cc"]
    except KeyError as exc:
        raise ValueError(f"Missing /tf_static transform {exc}") from exc

    out = Path(directory)
    frames = []
    seen = set()
    matches = 0
    for _, msg in _records(source, {_CLOUD: "sensor_msgs/msg/PointCloud2"}):
        ns = stamp_ns(msg)
        if ns not in images or ns not in infos or ns not in poses:
            continue
        if ns in seen:
            raise ValueError(f"Duplicate LiDAR stamp {ns}")
        seen.add(ns)
        matches += 1
        if (matches - 1) % stride:
            continue
        size, K = infos[ns]
        with Image.open(BytesIO(images[ns])) as picture:
            if picture.format != "JPEG" or picture.size != size:
                raise ValueError(f"Incompatible image or camera_info at {ns}")
            picture.load()
        scan = decode_scan(msg)
        out.mkdir(parents=True, exist_ok=True)
        row = {
            "time_ns": ns,
            "rgb": f"{view}-{ns}.jpg",
            "lidar": f"lidar-{ns}.npy",
            "K": K,
            "T_world_from_camera": (poses[ns] @ footprint_camera).tolist(),
        }
        (out / row["rgb"]).write_bytes(images[ns])
        np.save(out / row["lidar"], scan.points)
        frames.append(row)
    if not frames:
        raise ValueError("No exact image, camera_info, LiDAR and odometry capture matches")
    spec = {"T_camera_from_lidar": camera_lidar.tolist(), "frames": frames}
    path = out / "manifest.json"
    path.write_text(json.dumps(spec, indent=2) + "\n", encoding="utf-8")
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--view", choices=CAMERAS, default="front")
    parser.add_argument("--stride", type=int, default=1, help="Keep every Nth exact match")
    parser.add_argument("--build", action="store_true", help="Also reconstruct scene.ply")
    parser.add_argument("--voxel", type=float, default=0.18, help="Gaussian voxel width in metres")
    args = parser.parse_args()
    try:
        manifest = extract(args.recording, args.directory, args.view, args.stride)
        print(f"{manifest} ({len(json.loads(manifest.read_text())['frames'])} matched keyframes)")
        print(
            "Warning: moving objects can leave ghosts. Add exclusion masks before static reconstruction.",
            file=sys.stderr,
        )
        if args.build:
            path = args.directory / "scene.ply"
            count = reconstruct(manifest, path, voxel=args.voxel)
            print(f"{path} ({count} untrained Gaussians)")
    except (ValueError, OSError, McapError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
