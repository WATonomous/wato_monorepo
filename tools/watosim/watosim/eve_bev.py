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
"""WATO BEVFusion inputs and process definition for an isolated GPU graph.

Six or eight calibrated cameras share the LiDAR capture stamp. The scene was
trained with three forward cameras. Rear and side renders are extrapolations. Opacity
is reported separately from training-view coverage and detection quality.
"""

from __future__ import annotations

import hashlib
import json
import os
from concurrent.futures import ThreadPoolExecutor
from io import BytesIO
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image

from .eve_localization import ROOF

CAMERAS = tuple(f"camera_pano_{name}" for name in ("nn", "ne", "nw", "ss", "sw", "se", "ee", "ww"))
ENGINES = ("camera.backbone", "camera.vtransform", "fuser", "head.bbox")
MODELS = tuple(f"{name}.onnx" for name in (*ENGINES, "lidar.backbone.xyz"))
IMAGES = "/multi_camera_sync/multi_image_compressed"
INFO = "/multi_camera_sync/multi_camera_info"
DETECTIONS = "/perception/detections_3d_bev"
WIDTH, HEIGHT = 704, 256


def _check_file(path):
    if not path.is_file():
        raise FileNotFoundError(f"Missing BEVFusion model {path}")
    with path.open("rb") as src:
        head = src.read(64)
    if not head or head.startswith(b"version https://git-lfs.github.com/spec/"):
        raise ValueError(f"Empty BEVFusion model or Git LFS pointer at {path}")


def check_models(model_dir):
    """Verify the exported camera count and model hashes before starting ROS."""
    root = Path(model_dir).resolve()
    manifest = root / "camera_export.json"
    _check_file(manifest)
    metadata = json.loads(manifest.read_text())
    if not isinstance(metadata, dict) or not isinstance(metadata.get("sha256"), dict):
        raise ValueError("Expected sha256 entries in camera_export.json")
    count = metadata.get("num_cameras")
    if type(count) is not int or count not in (6, 8):
        raise ValueError("BEVFusion camera_export.json must specify 6 or 8 cameras")
    for name in MODELS:
        path = root / name
        _check_file(path)
        digest = hashlib.sha256()
        with path.open("rb") as src:
            for block in iter(lambda: src.read(1024 * 1024), b""):
                digest.update(block)
        if digest.hexdigest() != metadata["sha256"].get(name):
            raise ValueError(f"BEVFusion SHA-256 mismatch or missing hash for {name}")
    # WATO builds missing TensorRT plans on this machine. Serialized plans
    # must only be reused for this model export, GPU and TensorRT version.
    build = root / "build"
    for name in ENGINES:
        plan = build / f"{name}.plan"
        if plan.exists():
            _check_file(plan)
        else:
            directory = build if build.exists() else root
            if not directory.is_dir() or not os.access(directory, os.W_OK):
                raise PermissionError(f"BEVFusion needs a writable engine cache at {build}")
    return CAMERAS[:count]


def bev_nodes(model_dir):
    """The standalone WATO executable configures and activates itself."""
    names = check_models(model_dir)
    try:
        from ament_index_python.packages import PackageNotFoundError, get_package_prefix
        from deep_msgs.msg import MultiCameraInfo, MultiImageCompressed  # noqa: F401
    except ImportError as exc:
        raise RuntimeError(
            "Source ROS 2 with WATonomous deep_msgs and BEVFusion installed"
        ) from exc
    try:
        exe = Path(get_package_prefix("bevfusion")) / "lib/bevfusion/bevfusion_node"
    except PackageNotFoundError as exc:
        raise RuntimeError("Build and source cuda_bevfusion_vendor and bevfusion") from exc
    if not exe.is_file() or not os.access(exe, os.X_OK):
        raise FileNotFoundError(f"Missing WATO BEVFusion executable {exe}")
    # message_filters reads its input topic names from parameters. Outputs
    # and CameraInfo use the ordinary ROS remap mechanism.
    params = {
        "model_dir": Path(model_dir).resolve(),
        "image_width": WIDTH,
        "image_height": HEIGHT,
        "camera_names": "[" + ", ".join(names) + "]",
        "input_multi_image_compressed_topic": IMAGES,
        # The neural network consumes raw XYZ in sensor coordinates. A
        # base-frame point cloud would shift all elevations up by 2.11 m.
        "input_lidar_topic": ROOF,
        "lidar_frame_id": "lidar_cc",
        "target_frame": "map",
        "use_raw_images": "false",
        "confidence_threshold": 0.08,
        # The camera batch and both simulated point clouds have reliable
        # publishers. Do not lose a frame to best-effort fragment delivery.
        "qos_subscriber_reliability": "reliable",
        "sync_max_time_diff_ms": 1.0,
    }
    args = []
    for key, value in params.items():
        args.extend(["-p", f"{key}:={value}"])
    args += ["-r", f"camera_info:={INFO}", "-r", f"output_detections:={DETECTIONS}"]
    return [("bevfusion", "bevfusion_node", "bevfusion_node", "/", args)]


class BevRig:
    """CPU Gaussian camera renders, including depth-tested moving road users."""

    def __init__(self, sim, names):
        from .cpu_view import PreviewScene
        from .eve_rig import EveRig, camera_info

        with TemporaryDirectory() as tmp:
            scene = PreviewScene(Path(sim.tile) / "scene.ply", Path(tmp))
        rig = EveRig(sim.lidar, scene, width=1280)
        self.names = names
        self.scene = scene
        self.mounts = {name: rig.mounts[name] for name in self.names}
        self.intrinsics = {}
        for name in self.names:
            info = camera_info(rig.rig, name, 1280)
            # Render the rectified pinhole image. BEVFusion reads the K field
            # directly, so it must be the rectified projection, not raw K.
            k = np.asarray(info["p"], dtype=float).reshape(3, 4)[:, :3]
            # Apply the node's resize and bottom-aligned crop directly to
            # the virtual camera. Publishing network-sized images makes the
            # node's subsequent augmentation matrix the identity.
            scale = WIDTH / info["width"]
            k[:2] *= scale
            k[1, 2] -= int(info["height"] * scale) - HEIGHT
            if not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0:
                raise ValueError(f"Invalid EVE intrinsics for {name}")
            self.intrinsics[name] = k
        self.extrapolated = [name for name in self.names if name not in rig.support]
        self.opaque_fraction = {}

    def _image(self, state, body, name):
        from .actor_render import overlay_actors
        from .roadblock import overlay
        from .weather import active, apply_camera

        view = body @ self.mounts[name]
        k = self.intrinsics[name]
        raster = self.scene.raster(view, k, WIDTH, HEIGHT)
        alpha = raster[:, :, 3]
        opaque = float((alpha >= 0.9).mean())
        rgb = raster[:, :, :3] + (1 - alpha[:, :, None]) * np.array([0.49, 0.69, 0.91], "f")
        pixels = (rgb.clip(0, 1) * 255 + 0.5).astype("u1")
        depth = raster[:, :, 4]
        if state.get("barrier"):
            pixels = overlay(pixels, view, k, state["barrier"], depth)
        effects = depth.copy() if active(state.get("environment")) else None
        pixels = overlay_actors(
            pixels, view, k, state["actors"], depth, state.get("signal"), output_depth=effects
        )
        pixels = apply_camera(pixels, effects, state, view, k)
        data = BytesIO()
        Image.fromarray(pixels).save(data, format="JPEG", quality=90)
        return name, data.getvalue(), opaque

    def render(self, state):
        from .eve_rig_calibration import rigid

        # TileLidar.capture rotates rays by yaw in the level base_footprint
        # frame. Applying chassis bank or grade here would misalign the TF.
        body = rigid([state[k] for k in "xyz"], [0.0, 0.0, state["yaw"]])
        with ThreadPoolExecutor(max_workers=4) as pool:
            jobs = [pool.submit(self._image, state, body, name) for name in self.names]
            for job in jobs:
                name, jpeg, coverage = job.result()
                self.opaque_fraction[name] = coverage
                yield name, jpeg


class BevCameras:
    def __init__(self, node, sim, model_dir):
        names = check_models(model_dir)
        try:
            from deep_msgs.msg import MultiCameraInfo, MultiImageCompressed
        except ImportError as exc:
            raise RuntimeError(
                "Source WATonomous deep_msgs for the BEVFusion camera batch"
            ) from exc
        self.rig = BevRig(sim, names)
        self.info = node.create_publisher(MultiCameraInfo, INFO, 2)
        self.images = node.create_publisher(MultiImageCompressed, IMAGES, 2)
        self.batches = 0

    def static_transforms(self):
        from geometry_msgs.msg import TransformStamped
        from scipy.spatial.transform import Rotation

        result = []
        for name, mount in self.rig.mounts.items():
            msg = TransformStamped()
            msg.header.frame_id = "base_footprint"
            msg.child_frame_id = name
            p = msg.transform.translation
            p.x, p.y, p.z = mount[:3, 3].tolist()
            q = msg.transform.rotation
            q.x, q.y, q.z, q.w = Rotation.from_matrix(mount[:3, :3]).as_quat().tolist()
            result.append(msg)
        return result

    def publish(self, sim, ros_time):
        from sensor_msgs.msg import CameraInfo, CompressedImage
        from std_msgs.msg import Header

        header = Header(stamp=ros_time, frame_id="base_footprint")
        info = self.info.msg_type(header=header)
        images = self.images.msg_type(header=header)
        for name, jpeg in self.rig.render(sim.state()):
            cam = Header(stamp=ros_time, frame_id=name)
            k = self.rig.intrinsics[name]
            info.camera_infos.append(
                CameraInfo(
                    header=cam,
                    width=WIDTH,
                    height=HEIGHT,
                    distortion_model="plumb_bob",
                    d=[0.0] * 5,
                    k=k.ravel().tolist(),
                    r=np.eye(3).ravel().tolist(),
                    p=np.column_stack((k, np.zeros(3))).ravel().tolist(),
                )
            )
            images.images.append(
                CompressedImage(header=cam, format="rgb8; jpeg compressed bgr8", data=jpeg)
            )
        if tuple(i.header.frame_id for i in images.images) != self.rig.names:
            raise RuntimeError("Incomplete or misordered EVE camera batch")
        self.info.publish(info)
        self.images.publish(images)
        self.batches += 1
        return info, images

    def report(self):
        return {
            "batches": self.batches,
            "camera_names": list(self.rig.names),
            "extrapolated_cameras": self.rig.extrapolated,
            "last_opaque_fraction": dict(self.rig.opaque_fraction),
        }
