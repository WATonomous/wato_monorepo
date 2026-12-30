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
"""Test sensor math, failure paths and clock ordering without a GPU."""

import numpy as np
import pytest

from watosim.isaac import DEPTH_SIZE, FACES, IsaacWorker, depth_rig, scan_depth
from watosim.runtime import Options, Simulator
from watosim.scenario import Scenario
from watosim.sensing import HEIGHT, Lidar


def test_range_reconstruction():
    w, h = DEPTH_SIZE
    cube = np.broadcast_to(np.array([8, 12, 15, 9], dtype=np.float32)[:, None, None], (4, h, w))
    sensor = Lidar(37, noise=0)
    result = scan_depth(sensor, cube, 125)
    assert result.time_ns == 125 and result.points.shape == (16 * 720, 4)
    xyz = result.points[:, :3].reshape(16, 720, 3)
    np.testing.assert_allclose(
        xyz[13, ::180], [[8, 0, 0], [0, 12, 0], [-15, 0, 0], [0, -9, 0]], atol=1e-5
    )
    np.testing.assert_allclose(xyz[0, 0, 2], 8 * np.tan(np.deg2rad(-24)), atol=1e-5)
    np.testing.assert_allclose(xyz[13, 89, :2], [8, 8 * np.tan(np.deg2rad(44.5))], atol=1e-5)
    with pytest.raises(RuntimeError, match="no usable"):
        scan_depth(sensor, np.zeros_like(cube), 130)
    with pytest.raises(ValueError, match="four"):
        scan_depth(sensor, cube[:3], 130)


def test_mounts():
    pytest.importorskip("pxr")
    from pxr import Gf, Usd, UsdGeom

    stage = Usd.Stage.CreateInMemory()
    depth_rig(stage)
    for i, name in enumerate(FACES):
        camera = UsdGeom.Camera.Get(stage, name)
        m = camera.GetLocalTransformation()
        np.testing.assert_allclose(m.ExtractTranslation(), [0, 0, HEIGHT])
        np.testing.assert_allclose(
            m.TransformDir(Gf.Vec3d(0, 0, -1)),
            [np.cos(i * np.pi / 2), np.sin(i * np.pi / 2), 0],
            atol=1e-7,
        )


def test_requires_explicit_license(monkeypatch):
    monkeypatch.delenv("ACCEPT_EULA", raising=False)
    scenario = Scenario.load("crossing")
    with pytest.raises(RuntimeError, match="ACCEPT_EULA"):
        with IsaacWorker(scenario, Options()):
            pytest.fail()
    with pytest.raises(ValueError, match="views"):
        Simulator(scenario, Options(renderer="isaac"))


def test_clock_and_delivery(monkeypatch):
    s = Scenario.load("crossing", duration=0.2)
    calls = []
    monkeypatch.setattr(IsaacWorker, "__enter__", lambda self: self)

    def frame(self, tick, ego, bodies, rgb, depth):
        calls.append((tick, rgb, depth))
        return (
            {"front": np.zeros((180, 320, 3), np.uint8)} if rgb else {},
            np.full((4, *DEPTH_SIZE[::-1]), 10.0, np.float32) if depth else None,
        )

    monkeypatch.setattr(IsaacWorker, "capture", frame)
    data = list(
        Simulator(s, Options(renderer="isaac", cameras=("front",), lidar="isaac-depth")).frames()
    )
    assert calls == [(0, True, True), (4, False, True), (8, False, True), (12, True, True)]
    assert [f.tick for f in data if f.images] == [0, 12]
    assert data[s.delay_ticks].scan.time_ns == 0
    assert data[s.delay_ticks + 4].scan.time_ns == data[4].time_ns


def test_car_body_exclusion_keeps_close_side_returns():
    w, h = DEPTH_SIZE
    cube = np.full((4, h, w), np.inf, np.float32)
    # Rear glass inside the ego footprint, plus a wall outside its left side.
    cube[2, :, w // 2 - 10 : w // 2 + 10] = 1.65
    cube[1, :, w // 2 - 10 : w // 2 + 10] = 1.3
    pts = scan_depth(Lidar(37, noise=0.0), cube, 0).points
    assert len(pts) > 0 and (pts[:, 1] > 1.2).all()
    np.testing.assert_allclose(pts[:, 1], 1.3, atol=1e-6)
