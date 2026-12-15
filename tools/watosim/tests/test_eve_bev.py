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
"""Test model integrity, ROS topic wiring and calibrated multi-view sensor batches."""

import hashlib
import json
import shutil
import sys
from io import BytesIO
from types import SimpleNamespace

import numpy as np
import pytest
from PIL import Image

from watosim import eve_bev as bev


def _export(root, cameras):
    files = {name: name.encode() for name in bev.MODELS}
    for name, source in files.items():
        (root / name).write_bytes(source)
    hashes = {name: hashlib.sha256(content).hexdigest() for name, content in files.items()}
    (root / "camera_export.json").write_text(json.dumps({"num_cameras": cameras, "sha256": hashes}))


def test_bev_checks_the_actual_export(tmp_path):
    with pytest.raises(FileNotFoundError, match="camera_export.json"):
        bev.check_models(tmp_path)
    _export(tmp_path, 7)
    with pytest.raises(ValueError, match="6 or 8"):
        bev.check_models(tmp_path)
    _export(tmp_path, 8)
    assert bev.check_models(tmp_path) == bev.CAMERAS
    (tmp_path / "build").mkdir()
    (tmp_path / "build/fuser.plan").touch()
    with pytest.raises(ValueError, match="Empty"):
        bev.check_models(tmp_path)
    (tmp_path / "build/fuser.plan").write_bytes(b"cache")
    (tmp_path / "camera.backbone.onnx").write_bytes(b"wrong export")
    with pytest.raises(ValueError, match="SHA-256"):
        bev.check_models(tmp_path)
    (tmp_path / "camera.backbone.onnx").write_text("version https://git-lfs.github.com/spec/v1")
    with pytest.raises(ValueError, match="Git LFS"):
        bev.check_models(tmp_path)
    (tmp_path / "camera.backbone.onnx").unlink()
    with pytest.raises(FileNotFoundError, match="camera.backbone.onnx"):
        bev.check_models(tmp_path)


@pytest.fixture
def messages(monkeypatch):
    """Stand-ins for the message containers, never for the detector or the sensors."""

    def transform():
        return SimpleNamespace(
            header=SimpleNamespace(),
            transform=SimpleNamespace(translation=SimpleNamespace(), rotation=SimpleNamespace()),
        )

    modules = {
        "std_msgs.msg": SimpleNamespace(Header=SimpleNamespace),
        "geometry_msgs.msg": SimpleNamespace(TransformStamped=transform),
        "sensor_msgs.msg": SimpleNamespace(
            CameraInfo=SimpleNamespace, CompressedImage=SimpleNamespace
        ),
        "deep_msgs.msg": SimpleNamespace(
            MultiCameraInfo=lambda header: SimpleNamespace(header=header, camera_infos=[]),
            MultiImageCompressed=lambda header: SimpleNamespace(header=header, images=[]),
        ),
    }
    for name, module in modules.items():
        monkeypatch.setitem(sys.modules, name, module)
    return {}


@pytest.mark.parametrize("count", [6, 8])
def test_bev_output_comes_from_wato_node(tmp_path, monkeypatch, messages, count):
    _export(tmp_path, count)
    ament = SimpleNamespace(get_package_prefix=lambda pkg: tmp_path, PackageNotFoundError=KeyError)
    monkeypatch.setitem(sys.modules, "ament_index_python.packages", ament)
    with pytest.raises(FileNotFoundError, match="executable"):
        bev.bev_nodes(tmp_path)
    path = tmp_path / "lib/bevfusion/bevfusion_node"
    path.parent.mkdir(parents=True)
    path.touch(mode=0o700)
    (node,) = bev.bev_nodes(tmp_path)
    assert node[:4] == ("bevfusion", "bevfusion_node", "bevfusion_node", "/")
    args = dict(arg.split(":=", 1) for arg in node[-1][1::2])
    assert args["qos_subscriber_reliability"] == "reliable"
    assert args["camera_names"][1:-1].split(", ") == list(bev.CAMERAS[:count])
    assert args["input_lidar_topic"] == "/lidar_cc/velodyne_points"
    assert args["lidar_frame_id"] == "lidar_cc" and args["target_frame"] == "map"
    assert float(args["sync_max_time_diff_ms"]) == 1.0
    assert args["camera_info"] == bev.INFO
    assert args["input_multi_image_compressed_topic"] == bev.IMAGES
    assert args["output_detections"] == "/perception/detections_3d_bev"
    assert int(args["image_width"]) == 704 and int(args["image_height"]) == 256


@pytest.mark.skipif(shutil.which("c++") is None, reason="CPU camera requires C++17")
def test_all_eight_views_use_distinct_extrinsics_and_same_stamp(tmp_path, demo_tile, messages):
    from watosim.drive import TileDrive
    from watosim.eve_rig import CALIBRATION

    _export(tmp_path, 8)
    sim = TileDrive(demo_tile, traffic="dynamic")

    def publisher(cls, topic, depth):
        return SimpleNamespace(msg_type=cls, publish=lambda msg: messages.update({topic: msg}))

    camera = bev.BevCameras(SimpleNamespace(create_publisher=publisher), sim, tmp_path)
    transforms = camera.static_transforms()
    assert [t.child_frame_id for t in transforms] == list(bev.CAMERAS)
    assert all(t.header.frame_id == "base_footprint" for t in transforms)
    assert len({tuple(vars(t.transform.rotation).values()) for t in transforms}) == 8
    stamp = SimpleNamespace(sec=1, nanosec=123)
    camera.publish(sim, stamp)
    assert set(messages) == {bev.IMAGES, bev.INFO}
    assert all(m.header.stamp == stamp for m in messages.values())
    images = messages[bev.IMAGES].images
    infos = messages[bev.INFO].camera_infos
    assert [i.header.frame_id for i in images] == list(bev.CAMERAS)
    assert len({i.data for i in images}) == len(images)
    calibration = json.loads(CALIBRATION.read_text())
    for info, image in zip(infos, images, strict=True):
        assert info.header == image.header and image.header.stamp == stamp
        assert Image.open(BytesIO(image.data)).size == (info.width, info.height) == (704, 256)
        assert info.d == [0.0] * 5
        p = np.array(calibration["cameras"][info.header.frame_id]["p"]).reshape(3, 4)
        cropped = np.array([[0.55, 0, 0], [0, 0.55, -307], [0, 0, 1]]) @ p
        np.testing.assert_allclose(info.k, cropped[:, :3].ravel())
        np.testing.assert_allclose(info.p, cropped.ravel())
    report = camera.report()
    assert report["batches"] == 1
    assert set(report["extrapolated_cameras"]) == set(bev.CAMERAS[3:])
    assert set(report["last_opaque_fraction"]) == set(bev.CAMERAS)
