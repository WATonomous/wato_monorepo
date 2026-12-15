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
"""The detailed road users must agree across simulation, WebGL and optical cameras."""

import numpy as np
import pytest
from PIL import Image

from watosim.actor_render import overlay_actors
from watosim.reality_view import chase_pose
from watosim.tile_traffic import CAR_SIZE, SUV_SIZE
from watosim.traffic_cars import ROOT, geometry, load_car, vertex_buffer


@pytest.fixture(params=["sedan", "suv"])
def car(request):
    sedan = request.param == "sedan"
    length, width, height = CAR_SIZE if sedan else SUV_SIZE
    return {
        "kind": "car",
        "model": request.param,
        "length": length,
        "width": width,
        "height": height,
        "color": "#205380" if sedan else "#DBDCD8",
        "x": 9.0,
        "y": 0.0,
        "z": 0.0,
        "yaw": 0.0,
        "phase": 0.0,
    }


def test_rolling_geometry_preserves_ground_and_body(car):
    start, _, mesh = geometry(car)
    size = [car["length"], car["width"], car["height"]]
    np.testing.assert_allclose(mesh["size"], size, atol=1e-5)
    np.testing.assert_allclose(np.ptp(start, axis=0), size, atol=1e-5)
    turned, _, _ = geometry({**car, "phase": np.pi / 2})
    body = mesh["wheel"] == 0
    np.testing.assert_array_equal(turned[body], start[body])
    assert mesh["hubs"].shape == (4, 3)
    for wheel, hub in enumerate(mesh["hubs"], 1):
        mask = mesh["wheel"] == wheel
        pivot = hub - mesh["offset"] + [car["x"], car["y"], car["z"]]
        before, after = start[mask] - pivot, turned[mask] - pivot
        # A forward quarter-turn takes the top of each tire toward the nose.
        np.testing.assert_allclose(after, before[:, [2, 1, 0]] * [1, 1, -1], atol=2e-6)
        for frame in (start, turned):
            assert frame[mask, 2].min() == pytest.approx(car["z"], abs=0.001)


def test_webgl_64_byte_corner_layout(car):
    mesh = load_car(car["model"])
    source = mesh["triangles"].ravel()
    data = np.frombuffer(vertex_buffer(car["model"]), dtype="<f4")
    assert np.isfinite(data).all()
    np.testing.assert_array_equal(data[:3], mesh["size"])
    assert data[3] == len(source)
    corners = data[4:].reshape(len(source), 16)
    np.testing.assert_allclose(corners[:, :3], mesh["vertices"][source] - mesh["offset"])
    np.testing.assert_array_equal(corners[:, 3:6], mesh["normals"][source])
    np.testing.assert_array_equal(corners[:, 6:8], mesh["uv"][source])
    np.testing.assert_allclose(corners[:, 8:11], mesh["rgb"].repeat(3, axis=0) / 255)
    np.testing.assert_array_equal(corners[:, 11], mesh["material"].repeat(3))
    wheel = mesh["wheel"][source]
    np.testing.assert_array_equal(corners[:, 15], wheel > 0)
    np.testing.assert_array_equal(corners[wheel == 0, 12:15], 0)
    rolling = wheel > 0
    pivot = mesh["hubs"][wheel[rolling] - 1]
    np.testing.assert_allclose(
        corners[rolling, 12:15], mesh["vertices"][source[rolling]] - pivot, atol=1e-6
    )


def test_suv_atlas_matches_optical_camera_face_colors():
    mesh = load_car("suv")
    uv = mesh["uv"][mesh["triangles"]].mean(axis=1)
    assert np.all((uv >= 0) & (uv <= 1))
    with Image.open(ROOT / "suv-atlas.jpg") as atlas:
        # The shader flips V when sampling the top-down JPEG. The CPU renderer
        # stores that sample at every triangle's centroid.
        x, y = np.rint(uv * (np.array(atlas.size) - 1)).astype(int).T
        rgb = np.asarray(atlas)[atlas.height - 1 - y, x]
    np.testing.assert_allclose(rgb, mesh["rgb"], atol=3)


def test_camera_mesh_respects_partial_depth_occlusion(car):
    pytest.importorskip("embreex")
    if car["model"] == "suv":
        car["yaw"] = np.pi
    rgb = np.full((180, 320, 3), 135, dtype=np.uint8)
    cam = chase_pose([0, 0, 0], 0, 0, 0, 1.45)
    K = np.array([[240, 0, 160], [0, 240, 90], [0, 0, 1]])
    full = overlay_actors(rgb, cam, K, [car])
    changed = np.any(full != rgb, axis=2)
    assert changed[:, :160].sum() > 1000 and changed[:, 160:].sum() > 1000
    depth = np.full(rgb.shape[:2], 4.0, np.float32)
    depth[:, 160:] = 30.0
    partial = overlay_actors(rgb, cam, K, [car], depth=depth)
    np.testing.assert_array_equal(partial[:, :160], rgb[:, :160])
    np.testing.assert_array_equal(partial[:, 160:], full[:, 160:])
