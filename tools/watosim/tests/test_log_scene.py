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
"""No recordings required. Write ROS 2 MCAP with real sensor rates and delayed scans."""

import json
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from watosim.log_scene import _pose_at, _rectified, _xyz, extract
from watosim.reconstruct import reconstruct
from watosim.render import CameraRig
from watosim.ros import RosBag
from watosim.runtime import Options, Simulator
from watosim.scenario import Scenario
from watosim.sensing import HEIGHT
from watosim.types import Pose


@pytest.fixture()
def recording(tmp_path):
    path = tmp_path / "sample.mcap"
    sim = Simulator(
        Scenario.load("empty", duration=0.45, delay=2),
        Options(cameras=("front",), fps=10, size=(80, 45)),
    )
    bag = RosBag(str(path))
    try:
        for frame in sim.frames():
            # Travel exactly 1 m/s along the X axis at a large projected origin.
            bag.write(replace(frame, estimate=Pose(500000 + frame.time_ns * 1e-9, 4800000, 0)))
    finally:
        bag.close()
    return path


def test_asynchronous_capture_times_and_tf_chain(tmp_path, recording):
    out = tmp_path / "frames"
    path = extract(recording, out, start=0.09, duration=0.3)
    spec = json.loads(path.read_text())
    assert spec["world_frame"] == "map" and spec["body_frame"] == "base_footprint"
    assert spec["selected_images"] == 3
    assert (out / "projection.png").is_file()
    calibration = CameraRig(width=80, height=45).calibration()
    mount = np.asarray(calibration["T_body_from_camera"])
    poses = spec["frames"]
    assert [p["time_ns"] for p in poses] == [100_000_000, 200_000_000, 300_000_000]
    assert poses[0]["time_ns"] != poses[0]["lidar_ns"]
    for p in poses:
        ti, tl = p["time_ns"] * 1e-9, p["lidar_ns"] * 1e-9
        assert abs(ti - tl) < 0.045
        world = np.eye(4)
        world[:2, 3] = (500000 + ti, 4800000)
        lidar = np.eye(4)
        lidar[2, 3] = HEIGHT
        lidar[0, 3] = tl - ti
        np.testing.assert_allclose(p["K"], calibration["K"])
        np.testing.assert_allclose(p["T_world_from_camera"], world @ mount, atol=1e-9)
        np.testing.assert_allclose(
            p["T_camera_from_lidar"], np.linalg.inv(mount) @ lidar, atol=1e-8
        )
        assert p["projected_pixels"] > 0
        assert np.load(out / p["lidar"]).shape[1] == 3
    assert reconstruct(path, out / "seed.ply") > 0
    with pytest.raises(ValueError, match="No projected"):
        extract(recording, tmp_path / "none", start=0.09, duration=0.02, skew_ms=1)


def test_surveyed_override(tmp_path, recording):
    mount = CameraRig().calibration()["T_body_from_camera"]
    lidar = np.eye(4)
    lidar[2, 3] = HEIGHT
    calibration = tmp_path / "mounts.json"
    bundle = {
        "body_frame": "base_footprint",
        "camera_frame": "camera_pano_nn",
        "lidar_frame": "lidar_cc",
        "T_body_from_camera": mount,
        "T_body_from_lidar": lidar.tolist(),
    }
    calibration.write_text(json.dumps(bundle))
    mask = np.zeros((45, 80), dtype=np.uint8)
    mask[:, :6] = 255
    np.save(tmp_path / "mask.npy", mask)
    result = extract(
        recording, tmp_path / "out", calibration=calibration, stride=2, mask=tmp_path / "mask.npy"
    )
    records = json.loads(result.read_text())["frames"]
    assert len(records) == 3
    for row in records:
        np.testing.assert_array_equal(np.load(result.parent / row["mask"]), mask != 0)
    np.testing.assert_allclose(
        records[0]["T_camera_from_lidar"], np.linalg.inv(mount) @ lidar, atol=1e-8
    )
    calibration.write_text(json.dumps({**bundle, "camera_frame": "another"}))
    with pytest.raises(ValueError, match="ID mismatch"):
        extract(recording, tmp_path / "invalid", calibration=calibration)


def test_slerp_no_extrapolation_and_gap_limit():
    # A 90-degree X-axis turn with antipodal quaternion encoding.
    poses = {
        0: (np.zeros(3), np.array([1, 0, 0, 0])),
        200: (np.array([2, 4, 6]), -np.array([1, 1, 0, 0]) / np.sqrt(2)),
    }
    transform = _pose_at(poses, sorted(poses), 100, 350)
    np.testing.assert_allclose(transform[:3, 3], [1, 2, 3])
    np.testing.assert_allclose(transform[:3, 1], [0, np.sqrt(0.5), np.sqrt(0.5)])
    assert _pose_at(poses, sorted(poses), 100, 190) is None
    assert _pose_at(poses, sorted(poses), 201, 350) is None


def test_padded_big_endian_and_nonfinite_points():
    values = np.array([[0, 3, 2, 1, 9], [0, 4, np.nan, 4, 9]], dtype=">f4")
    fields = [
        SimpleNamespace(name=k, offset=4 * i, count=1, datatype=7) for i, k in enumerate("izyx")
    ]
    cloud = SimpleNamespace(
        height=2,
        width=1,
        point_step=16,
        row_step=20,
        fields=fields,
        is_bigendian=True,
        data=values.tobytes(),
    )
    np.testing.assert_array_equal(_xyz(cloud), [[1, 2, 3]])
    cloud.row_step = 10
    with pytest.raises(ValueError, match="layout"):
        _xyz(cloud)


def test_rectification_uses_projection():
    r = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
    p = np.array([[33, 0, 12, 0], [0, 32, 13, 0], [0, 0, 1, 0]])
    info = SimpleNamespace(
        k=np.eye(3),
        r=r.ravel(),
        p=p.ravel(),
        binning_x=0,
        binning_y=0,
        roi=SimpleNamespace(x_offset=0, y_offset=0),
    )
    k, correction = _rectified(info)
    np.testing.assert_array_equal(k, p[:, :3])
    np.testing.assert_array_equal(correction[:3, :3], r.T)
    p[0, 3] = 3
    with pytest.raises(ValueError, match="monocular"):
        _rectified(info)


def test_reanchor_first_body_pose(tmp_path, recording):
    from watosim.render import align_recording

    path = extract(recording, tmp_path / "frames", start=0.09, duration=0.3)
    frames = json.loads(path.read_text())["frames"]
    alignment = align_recording(path, Pose(1, 2, np.pi / 2))
    a, b = [alignment @ row["T_world_from_body"] for row in frames[:2]]
    np.testing.assert_allclose(a[:3, 3], [1, 2, 0], atol=1e-8)
    np.testing.assert_allclose(b[:3, 3], [1, 2.1, 0], atol=1e-8)
