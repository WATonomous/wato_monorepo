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
from math import cos, pi, sin

import numpy as np
import pytest
from PIL import Image

from watosim.render import CAMERA_MOUNTS, VIEWS, CameraRig
from watosim.splats import GaussianCloud, write_demo_ply
from watosim.types import Body, Pose

EGO = Pose(0, 0, 0)
ROAD = ((-50.0, 0.0), (0.0, 0.0), (80.0, 0.0))
VAN = Body("van", "van", Pose(9, 0, 0), 4.0, 2.0, 2.8)
BIKE = Body("bike", "cyclist", Pose(18, 0.1, pi / 2), 1.8, 0.55, 1.7)


def test_masks_and_true_depth_are_independent_of_input_order():
    r = CameraRig(width=321, height=181)
    van, z = r.capture_rgbd(EGO, (VAN,), ROAD)
    behind, z2 = r.capture_rgbd(EGO, (BIKE, VAN), ROAD)
    assert np.array_equal(behind, van)
    assert np.array_equal(z, z2)
    assert np.array_equal(behind, r.capture(EGO, (VAN, BIKE), ROAD)["front"])
    # The centre ray crosses the elevated van body before touching pavement.
    assert 6 < z[90, 160] < 6.4
    assert z[0, 160] == 0
    assert z[-1, 160] > 0
    assert not np.array_equal(van, r.capture(EGO, (BIKE,), ROAD)["front"])
    close = Body("bike", "cyclist", Pose(6, 0, pi / 2), 1.8, 0.55, 1.7)
    assert not np.array_equal(van, r.capture(EGO, (VAN, close), ROAD)["front"])


def test_calibration_six_directions_and_png(tmp_path):
    r = CameraRig(width=201, height=119)
    for name, (_, _, _, yaw, _) in CAMERA_MOUNTS.items():
        info = r.calibration(name)
        T = np.array(info["T_body_from_camera"])
        K = np.array(info["K"])
        np.testing.assert_allclose(T[:3, :3].T @ T[:3, :3], np.eye(3), atol=1e-6)
        assert np.linalg.det(T[:3, :3]) == pytest.approx(1.0)
        u, v, d = K @ np.array([0, 0, 1])
        assert (u / d, v / d) == (100, 59)
        theta = yaw * pi / 180
        body = Body("car", "car", Pose(cos(theta) * 10, sin(theta) * 10, theta), 4.1, 2.0, 2.0)
        _, z = r.capture_rgbd(EGO, (body,), ROAD, name)
        assert 6 < z[59, 100] < 8
    images = r.capture(EGO, (VAN,), ROAD, VIEWS)
    outputs = r.save_png(images, tmp_path / "views")
    assert tuple(outputs) == VIEWS
    for key, path in outputs.items():
        rgb = images[key]
        assert rgb.dtype == np.uint8 and rgb.shape == (119, 201, 3)
        with Image.open(path) as picture:
            assert np.array_equal(rgb, np.asarray(picture))


def test_path_is_chase_only_and_road_respects_yaw():
    rig = CameraRig()
    before = rig.capture(EGO, (), ROAD, ("chase", "front"))
    after = rig.capture(EGO, (), ROAD, ("chase", "front"), path=[(0, 0), (30, 0)])
    assert np.array_equal(before["front"], after["front"])
    assert not np.array_equal(before["chase"], after["chase"])
    road = tuple((8.0, 15.0 + x) for x, _ in ROAD)
    rotated = rig.capture(Pose(8.0, 15.0, pi / 2), (), road)
    assert np.mean(rotated["front"] != before["front"]) < 0.001
    assert np.any((before["front"] == (255, 209, 94)).all(axis=2))
    with pytest.raises(ValueError, match="Unknown view"):
        rig.capture(EGO, (), ROAD, ("unknown",))


def _ply(path, encoding="ascii", qx=0):
    names = [
        "x",
        "y",
        "z",
        "nx",
        "ny",
        "nz",
        "f_dc_0",
        "f_dc_1",
        "f_dc_2",
        "f_rest_0",
        "opacity",
        "scale_0",
        "scale_1",
        "scale_2",
        "rot_0",
        "rot_1",
        "rot_2",
        "rot_3",
    ]
    header = f"ply\nformat {encoding} 1.0\nelement vertex 1\n"
    header += "".join(f"property float {key}\n" for key in names)
    row = np.array([15, 0, 1.5, 0, 0, 0, 2, -2, 2, 0, 4, -3, -1, -4, 1, qx, 0, 0])
    with path.open("wb") as f:
        f.write((header + "end_header\n").encode("ascii"))
        if encoding == "ascii":
            np.savetxt(f, row[None, :])
        else:
            f.write(row.astype(">f4" if encoding == "binary_big_endian" else "<f4").tobytes())


@pytest.mark.parametrize("encoding", ["ascii", "binary_little_endian", "binary_big_endian"])
def test_ply_decodes_color_opacity_scale_and_registration(tmp_path, encoding):
    path = tmp_path / "scene.ply"
    _ply(path, encoding, 1)
    transform = np.diag([2.0, 2.0, 2.0, 1.0])
    transform[0, 3] = 3.0
    model = GaussianCloud.read(path, transform)
    np.testing.assert_allclose(model.means, [[33.0, 0.0, 3.0]])
    np.testing.assert_allclose(model.rgb, [[255, 0, 255]])
    assert model.opacity[0] == pytest.approx(1 / (1 + np.exp(-4)))
    # A quarter-turn about x swaps the y,z axes of a non-spherical Gaussian.
    np.testing.assert_allclose(model.covariance[0].diagonal(), 4 * np.exp([-6, -8, -2]), rtol=1e-5)


def test_splat_occlusion_and_orientation(tmp_path):
    path = tmp_path / "scene.ply"
    _ply(path)
    r = CameraRig(str(path))
    baseline = CameraRig()

    def shape(rig):
        mask = (
            baseline.capture(EGO, (), ROAD)["front"] != rig.capture(EGO, (), ROAD)["front"]
        ).any(axis=-1)
        y, x = np.where(mask)
        return np.ptp(x), np.ptp(y)

    x, y = shape(r)
    assert x > y * 2
    _ply(path, qx=1)
    x, y = shape(CameraRig(str(path)))
    assert y > x * 2
    assert np.array_equal(
        r.capture(EGO, (VAN,), ROAD)["front"], baseline.capture(EGO, (VAN,), ROAD)["front"]
    )
    with pytest.raises(ValueError, match="opaque"):
        r.capture_rgbd(EGO, (), ROAD)


def test_demo_and_bad_inputs(tmp_path):
    p = tmp_path / "demo.ply"
    write_demo_ply(p)
    rig = CameraRig(str(p))
    rgb = rig.capture(EGO, (), ROAD, VIEWS)
    clean = CameraRig().capture(EGO, (), ROAD, VIEWS)
    assert not np.array_equal(rgb["front"], clean["front"])
    # Edge-on trees outside the cone must never obscure the whole side image.
    assert np.mean(rgb["front_left"] == clean["front_left"]) > 0.5
    assert np.array_equal(rgb["rear"], clean["rear"])
    with pytest.raises(ValueError, match="affine"):
        GaussianCloud.read(p, np.zeros((4, 4)))
    p.write_bytes(b"ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nend_header\n1\n")
    with pytest.raises(ValueError, match="Missing 3DGS"):
        CameraRig(str(p))


@pytest.mark.parametrize("count", [2, 128])
def test_opacity_order_matches_sparse_and_batched_compositors(count):
    # At the exact centre a half-transparent red Gaussian overlaps a green
    # Gaussian of the same opacity, against a blue background.
    centers = np.tile((3.0, 0.0, 4.0), (count, 1))
    centers[:2] = ((0.0, 0.0, 4.0), (0.0, 0.0, 7.0))
    rgb = np.zeros((count, 3))
    rgb[:2] = ((255, 0, 0), (0, 255, 0))
    cloud = GaussianCloud(
        centers, np.tile(np.eye(3) * 0.01, (count, 1, 1)), rgb, np.full(count, 0.5)
    )
    image = np.zeros((31, 31, 3), dtype=np.uint8)
    image[..., 2] = 255
    cloud.composite(image, np.full((31, 31), np.inf), np.zeros(3), np.eye(3), 15.0, 0.1)
    np.testing.assert_allclose(image[15, 15], [127, 63, 63], atol=1)
