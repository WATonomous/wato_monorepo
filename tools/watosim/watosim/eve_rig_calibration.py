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
"""Rebuild the EVE snapshot from WATO Xacro, ROS camera YAML and an authorized MCAP."""

import argparse
import json
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .keyframes import _static
from .log_scene import _window

LIDARS = ("lidar_cc", "lidar_ne", "lidar_nw")
VIEWS = ("camera_pano_ne", "camera_pano_nn", "camera_pano_nw")
ROOT = "base_footprint"


def rigid(xyz, rpy):
    m = np.eye(4)
    m[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
    m[:3, 3] = xyz
    return m


def resolve(edges):
    frames = {ROOT: np.eye(4)}
    while len(frames) <= len(edges):
        size = len(frames)
        for child, (parent, matrix) in edges.items():
            if parent in frames:
                frames[child] = frames[parent] @ np.asarray(matrix)
        if len(frames) == size:
            raise ValueError("Disconnected EVE transform tree")
    return frames


def load_sources(repo):
    import xacro
    import yaml

    src = repo / "src/interfacing"
    urdf = src / "eve_description/urdf/eve_kia_soul_ev.xacro"
    model = ET.fromstring(xacro.process_file(str(urdf)).toxml())
    edges = {}
    for j in model.findall("joint[@type='fixed']"):
        origin = j.find("origin")
        m = rigid(*(np.fromstring(origin.get(k), sep=" ") for k in ("xyz", "rpy")))
        edges[j.find("child").get("link")] = (j.find("parent").get("link"), m.tolist())
    resolve(edges)
    cameras = {}
    for p in sorted((src / "calibration/camera_calib/config").glob("camera_*.yaml")):
        info = yaml.safe_load(p.read_text())
        cameras[p.stem] = {
            "width": info["image_width"],
            "height": info["image_height"],
            "distortion_model": info["distortion_model"],
            **{
                key: info[name]["data"]
                for key, name in zip(
                    "kdrp",
                    (
                        "camera_matrix",
                        "distortion_coefficients",
                        "rectification_matrix",
                        "projection_matrix",
                    ),
                    strict=True,
                )
            },
        }
    if set(cameras) != {e for e in edges if e.startswith("camera_")}:
        raise ValueError("Camera YAMLs and Xacro mounts differ")
    return edges, cameras


def extract(repo, mcap, scene, out):
    edges, cameras = load_sources(repo)
    topics = {"/tf_static": "tf2_msgs/msg/TFMessage"}
    topics.update(
        {
            f"/{k}/camera_info": "sensor_msgs/msg/CameraInfo"
            for k in cameras
            if k.startswith("camera_pano")
        }
    )
    topics.update({f"/{k}/velodyne_points": "sensor_msgs/msg/PointCloud2" for k in LIDARS})
    seen, beams = set(), {}
    for topic, msg, _ in _window(mcap, topics, 0, 3, 0):
        if topic in seen:
            continue
        if topic == "/tf_static":
            tf = {e.child_frame_id: e for e in msg.transforms}
            if not set(edges) <= set(tf):
                continue
            for child, (parent, t) in edges.items():
                if tf[child].header.frame_id != parent or not np.allclose(
                    _static(tf[child]), t, atol=1e-6
                ):
                    raise ValueError(f"Transform mismatch {child}")
        else:
            name = topic.split("/")[1]
            if name != msg.header.frame_id:
                raise ValueError(f"Unexpected sensor frame {name}")
            if name in cameras:
                for key, v in cameras[name].items():
                    got = getattr(msg, key)
                    if (
                        got != v
                        if isinstance(v, str)
                        else not np.allclose(got, v, atol=1e-6, rtol=0)
                    ):
                        raise ValueError(f"Camera mismatch {name} {key}")
            else:
                if (
                    msg.point_step != 22
                    or msg.is_bigendian
                    or [(f.name, f.offset) for f in msg.fields][:3]
                    != list(zip("xyz", (0, 4, 8), strict=True))
                ):
                    raise ValueError("Expected EVE Velodyne format")
                a = np.frombuffer(msg.data, dtype="3<f4,<f4,<u2,<f4").reshape(msg.height, msg.width)
                if not np.all(a["f2"] == np.arange(msg.width)):
                    raise ValueError("Unordered rings")
                x, y, z = a["f0"].T
                degrees = np.degrees(np.arctan2(z, np.hypot(x, y)))
                beams[name] = {
                    "rows": msg.height,
                    "elevations_deg": np.nanmedian(degrees, axis=1).astype(float).round(4).tolist(),
                }
        seen.add(topic)
        if seen == set(topics):
            break
    if seen != set(topics):
        raise ValueError(f"Missing feeds {set(topics) - seen}")
    with np.load(scene) as data:
        # The support envelope contains transforms of fitting views only, no source images.
        support = {k: [] for k in VIEWS}
        for name, pose, held in zip(data["names"], data["poses"], data["holdout"], strict=True):
            if not held:
                support["camera_pano_" + name.split("/")[1]].append(pose[:3].round(6).tolist())
    result = {
        "schema": "eve.rig.v1",
        "commit": subprocess.check_output(
            ["git", "-C", str(repo), "rev-parse", "HEAD"], text=True
        ).strip(),
        "edges": edges,
        "cameras": cameras,
        "lasers": beams,
        "support": support,
    }
    out.write_text(json.dumps(result, separators=(",", ":"), allow_nan=False) + "\n")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("repo", "mcap", "scene", "out"):
        p.add_argument(name, type=Path)
    extract(**vars(p.parse_args()))
