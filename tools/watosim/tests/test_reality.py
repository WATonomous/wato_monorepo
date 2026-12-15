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
"""CPU checks for the CUDA renderer's metric data contract and CLI wiring."""

import numpy as np
import pytest

from watosim import cli, reality_view
from watosim.reality_train import write_cloud
from watosim.reality_view import RecordedRoute, chase_pose
from watosim.splats import GaussianCloud


@pytest.mark.parametrize("yaw", [0, 0.48, -1.9])
def test_ego_is_centered_in_observer(yaw):
    center = np.array([12.0, 1.0, 0.8])
    mat = chase_pose(center, yaw, 18.0, 8.1, 4.15)
    np.testing.assert_allclose(mat[:3, :3].T @ mat[:3, :3], np.eye(3), atol=1e-10)
    np.testing.assert_allclose(np.linalg.det(mat[:3, :3]), 1)
    x, y, z = (center - mat[:3, 3]) @ mat[:3, :3]
    assert abs(x) < 1e-8 and z > 0 and y > 0
    assert 450 < 1140 * y / z + 450 < 850


def test_saved_cloud_roundtrip(tmp_path):
    p = tmp_path / "scene.ply"
    rgb = np.array([[0.21, 0.4, 0.78]])
    args = ([[1.0, 2.0, 3.0]], [0.0], np.log([[0.1, 0.2, 0.3]]), [[1.0, 0.0, 0.0, 0.0]])
    write_cloud(p, *args, rgb)
    g = GaussianCloud.read(p)
    np.testing.assert_allclose(g.means, [[1.0, 2.0, 3.0]])
    np.testing.assert_allclose(g.opacity, [0.5])
    np.testing.assert_allclose(g.rgb, rgb * 255, atol=2e-5)
    np.testing.assert_allclose(g.covariance[0], np.diag([0.01, 0.04, 0.09]), atol=1e-7)
    with pytest.raises(ValueError):
        write_cloud(p, *args, rgb * np.nan)
    assert len(GaussianCloud.read(p).means) == 1


def test_registered_cam_to_metric_coordinates():
    pytest.importorskip("scipy")
    from watosim.reality_tile import similarity

    a = np.array([[0.0, 0.0, 1.0], [1.0, 1.0, 2.0], [3.0, 0.0, 3.0], [7.0, 2.0, 1.0]])
    b = 2 * a[:, [1, 0, 2]] * [-1, 1, 1] + [12, 4, 9]
    s, r, t = similarity(a, b)
    assert np.linalg.det(r) == pytest.approx(1.0)
    np.testing.assert_allclose(s * (a @ r.T) + t, b)
    with pytest.raises(ValueError):
        similarity(a * 0, b)


def test_interpolated_route(tmp_path):
    pytest.importorskip("scipy")
    times = np.arange(25) * 0.1
    points = np.stack([5 * times, times * 0.0, 0.5 * times], 1)
    np.savez(tmp_path / "path.npz", points=points, times=times)
    route = RecordedRoute(tmp_path)
    pos, yaw, grade = route.at(0.75)
    np.testing.assert_allclose(pos, [3.75, 0.0, 0.375])
    assert yaw == pytest.approx(0.0) and grade == pytest.approx(np.arctan(0.1))
    np.savez(tmp_path / "path.npz", points=points[::-1], times=times)
    with pytest.raises(ValueError):
        RecordedRoute(tmp_path)


def test_observer_cli_preserves_files(monkeypatch, tmp_path):
    args = cli.parser().parse_args(
        ["reality-view", str(tmp_path), str(tmp_path / "render.mp4"), "--lower", "--no-surface"]
    )
    seen = {}

    def fake(tile, ply, plates, output, **kw):
        seen.update(kw)
        assert plates == tmp_path / "lower" and ply == tmp_path / "scene.ply"
        output.write_bytes(b"existing")

    monkeypatch.setattr(reality_view, "render", fake)
    assert cli.execute(args)["motion"] == "recorded"
    assert seen["lower"] and not seen["surface"]
    assert seen["fps"] == 30
    with pytest.raises(ValueError):
        cli.execute(args)
    assert args.output.read_bytes() == b"existing"
