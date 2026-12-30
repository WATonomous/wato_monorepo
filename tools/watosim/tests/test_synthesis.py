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
"""Analytic and asset-level checks for layered camera synthesis."""

import os
import shutil

import numpy as np
import pytest

from watosim.cpu_view import PreviewScene
from watosim.splats import GaussianCloud
from watosim.synthesis import Hit, _closest, _merge, _sample


def test_two_depths_are_composited_in_order(monkeypatch, tmp_path):
    if not shutil.which(os.environ.get("CXX", "c++")):
        pytest.skip("Requires a C++17 compiler")
    pytest.importorskip("torch")
    # Front 25% red at 2 m and rear 80% blue at 10 m. The mesh at 6 m
    # should get 75% visibility despite a weighted-average depth above 6 m.
    cloud = GaussianCloud(
        np.array([[0, 0, 2], [0, 0, 10]]),
        np.stack([np.eye(3)] * 2) * 0.1,
        np.array([[255, 0, 0], [0, 0, 255]]),
        np.array([0.25, 0.8]),
    )
    monkeypatch.setattr(GaussianCloud, "read", lambda _: cloud)
    camera = PreviewScene(tmp_path / "unused", tmp_path)
    cam = np.eye(4)
    k = np.array([[2, 0, 0.5], [0, 2, 0.5], [0, 0, 1]])
    static, prefix = camera.layers(cam, k, [[[0, 1, 6, 11]]])
    assert static[0, 0, 4] > 6
    np.testing.assert_allclose(prefix[0, 0, :2], 0)
    np.testing.assert_allclose(prefix[0, 0, 2], [0.25, 0, 0, 0.25, 0.5], atol=1e-6)
    np.testing.assert_allclose(prefix[0, 0, 3], [0.25, 0, 0.6, 0.85, 6.5], atol=1e-6)
    rgb, a, z = camera.render(cam, k, 1, 1)
    np.testing.assert_allclose(static, np.dstack((rgb.numpy(), a.numpy(), z.numpy())), atol=1e-6)
    from watosim.synthesis import SKY

    baseline = static[0, :, :3] + (1 - static[0, :, 3:4]) * SKY
    fused, depth = _merge(
        static[0], baseline, prefix[0, :, 2], np.array([6]), np.array([[0, 1, 0, 1]])
    )
    np.testing.assert_allclose(fused, [[0.25, 0.75, 0]], atol=1e-6)
    np.testing.assert_allclose(depth, [5.0])
    for z in ([-1, 0, 1, 2], [np.nan, 0, 0, 0], [1, 2, 3]):
        with pytest.raises(ValueError, match="optical depths"):
            camera.layers(cam, k, [[z]])


def test_frontmost_mesh_chosen_per_subpixel_independent_of_order():
    def part(z):
        return Hit({}, np.arange(2), np.zeros(2), np.array(z), np.zeros((2, 3)), np.zeros((2, 4)))

    for i in range(2):
        close = part([1, 5])
        far = part([3, 2])
        z = _closest([close, far] if i else [far, close])
        np.testing.assert_array_equal(z[0, 0], [1, 2, 0, 0])
        np.testing.assert_array_equal(close.indices, [0])
        np.testing.assert_array_equal(far.indices, [1])


def test_obj_texture_coordinates_interpolate_and_flip():
    tex = np.array([[[255, 0, 0], [0, 255, 0]], [[0, 0, 255], [255, 255, 255]]], "u1")
    rgb = _sample(tex, np.array([[0, 0], [0, 1], [1, 1], [0.5, 0.5]]))
    np.testing.assert_allclose(rgb, [[0, 0, 1], [1, 0, 0], [0, 1, 0], [0.5, 0.5, 0.5]])


def test_render_traffic_with_weather(tmp_path, demo_tile):
    pytest.importorskip("scipy")
    pytest.importorskip("embreex")
    torch = pytest.importorskip("torch")
    from watosim.drive import TileDrive
    from watosim.splats import write_demo_ply
    from watosim.synthesis import SynthesisFront

    torch.set_num_threads(2)
    if not shutil.which(os.environ.get("CXX", "c++")):
        pytest.skip("Requires a C++17 compiler")
    write_demo_ply(tmp_path / "scene.ply")
    cam = SynthesisFront(tmp_path, tmp_path)
    # Include the textured oncoming SUV in the front camera.
    simulation = TileDrive(demo_tile, traffic="mixed", start=100)
    row = simulation.state()
    row["environment"] = {"rain": 0.2, "visibility": 150, "exposure": 0}
    plain = cam.frame(dict(row, actors=[]))
    frame = cam.frame(row)
    assert frame.shape == (512, 640, 3) and frame.dtype == np.uint8
    assert cam.last["atlas_rays"] > 0 and not cam.last["appearance"]
    assert (frame != plain).sum() > 100
