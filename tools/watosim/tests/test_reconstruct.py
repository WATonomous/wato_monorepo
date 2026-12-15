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
import json

import numpy as np
import pytest
from PIL import Image

from watosim.reconstruct import reconstruct, write_example
from watosim.render import CameraRig
from watosim.splats import GaussianCloud
from watosim.types import Pose


def _dataset(folder, lidar=False):
    # Known principal point at (1, 0), two static rays, one masked dynamic ray.
    rgb = np.array([[[255, 0, 0], [0, 255, 0], [0, 0, 255]]], dtype=np.uint8)
    Image.fromarray(rgb).save(folder / "camera.png")
    Image.fromarray(np.array([[0, 0, 255]], dtype=np.uint8)).save(folder / "mask.png")
    sample = {"rgb": "camera.png", "mask": "mask.png", "T_world_from_camera": np.eye(4).tolist()}
    if lidar:
        # Two returns share one pixel. A closer one must win over a farther one.
        xyz = np.array(
            [
                [-1.0, 0.0, 2.0, 0.3],
                [-2.0, 0.0, 4.0, 0.4],
                [0.0, 0.0, 2.0, 0.5],
                [1.0, 0.0, 2.0, 0.4],
                [0.0, 0.0, -3.0, 0.5],
                [0.0, 10.0, 2.0, 0.5],
            ]
        )
        np.save(folder / "roof.npy", xyz)
        sample["lidar"] = "roof.npy"
        sample["T_camera_from_lidar"] = np.eye(4).tolist()
    else:
        pixels = np.array([[2000, 2000, 2000]], dtype=np.uint16)
        Image.fromarray(pixels).save(folder / "depth.png")
        sample["depth"] = "depth.png"
        sample["depth_scale"] = 0.001
    return {"K": [[2, 0, 1], [0, 2, 0], [0, 0, 1]], "frames": [sample]}


def _run(folder, spec, voxel=0.125):
    source = folder / "manifest.json"
    output = folder / "scene.ply"
    source.write_text(json.dumps(spec))
    count = reconstruct(source, output, voxel=voxel)
    cloud = GaussianCloud.read(output)
    assert count == len(cloud.means)
    return cloud


@pytest.mark.parametrize("lidar", [True, False])
def test_pose_mask_intrinsics_nearest_lidar_and_color(tmp_path, lidar):
    spec = _dataset(tmp_path, lidar)
    spec["frames"][0]["T_world_from_camera"][0][3] = 500000.0625
    scene = _run(tmp_path, spec)
    np.testing.assert_allclose(
        scene.means, [[499999.0625, 0, 2], [500000.0625, 0, 2]], atol=1e-8, rtol=0
    )
    np.testing.assert_allclose(scene.rgb, [[255, 0, 0], [0, 255, 0]], atol=1e-4)
    np.testing.assert_allclose(scene.opacity, 0.85)


def test_downsampling_fuses_multiple_frames_and_keeps_double_positions(tmp_path):
    spec = _dataset(tmp_path)
    frame = spec["frames"][0]
    frame["T_world_from_camera"][0][3] = 500000.011
    moved = np.array(frame["T_world_from_camera"])
    moved[0, 3] += 0.04
    Image.fromarray(np.full((1, 3, 3), 128, dtype=np.uint8)).save(tmp_path / "other.png")
    spec["frames"].append({**frame, "rgb": "other.png", "T_world_from_camera": moved.tolist()})
    scene = _run(tmp_path, spec)
    assert len(scene.means) == 2
    np.testing.assert_allclose(scene.means[:, 0], [499999.031, 500000.031], atol=1e-8, rtol=0)
    np.testing.assert_allclose(scene.rgb, [[191.5, 64, 64], [64, 191.5, 64]], atol=1e-4)


def test_missing_scale_bad_calibration_and_empty_scene(tmp_path):
    spec = _dataset(tmp_path)
    frame = spec["frames"][0]
    del frame["depth_scale"]
    with pytest.raises(ValueError, match="depth_scale"):
        _run(tmp_path, spec)
    frame["depth_scale"] = 0.001
    frame["T_world_from_camera"][0][0] = 2
    with pytest.raises(ValueError, match="rigid"):
        _run(tmp_path, spec)
    frame["T_world_from_camera"][0][0] = 1
    Image.fromarray(np.ones((1, 3), dtype=np.uint8)).save(tmp_path / "mask.png")
    with pytest.raises(ValueError, match="No valid static samples"):
        _run(tmp_path, spec)


def test_example_reconstructs_and_renders(tmp_path):
    path = write_example(tmp_path)
    assert np.array(Image.open(tmp_path / "exclude0.png")).any()
    ply = tmp_path / "demo.ply"
    assert reconstruct(path, ply, voxel=0.25, max_depth=20) > 100
    ego = Pose(0.7, 0.0, 0.0)
    road = ((-20.0, 0.0), (60.0, 0.0))
    rendered = CameraRig(str(ply), 160, 90).capture(ego, (), road)["front"]
    clean = CameraRig(None, 160, 90).capture(ego, (), road)["front"]
    assert np.count_nonzero(rendered != clean) > 100
