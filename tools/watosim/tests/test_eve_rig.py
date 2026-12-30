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
"""EVE rig geometry, unsupported views and wire format."""

import json
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("scipy")
from watosim.eve_rig import (
    CALIBRATION,
    CLOUD,
    EveRig,
    _rays,
    _visibility,
    camera_info,
    cast,
    supported,
)
from watosim.eve_rig_calibration import LIDARS, VIEWS, resolve
from watosim.eve_rig_eval import inspect
from watosim.ros import RosBag

RIG = json.loads(CALIBRATION.read_text())


def test_reference_frames_and_rectification():
    assert len(RIG["edges"]) == 24
    mounts = resolve(RIG["edges"])
    assert len(RIG["cameras"]) == 12
    np.testing.assert_allclose(mounts["lidar_cc"][:3, 3], [0, 0, 2.11])
    np.testing.assert_allclose(
        mounts["lidar_ne"][:3, 3], [0.970003, -0.876806, 1.244756], atol=1e-6
    )
    nn = mounts["camera_pano_nn"]
    np.testing.assert_allclose(nn[:3, 2], [1, 0, 0], atol=1e-8)
    np.testing.assert_allclose(nn[:3, 3], [0.240676, 0, 1.977], atol=1e-8)
    small = camera_info(RIG, "camera_pano_nn", 320)
    assert small["height"] == 256
    assert small["k"][0] == pytest.approx(1046.421954 / 4)
    assert small["p"][0] == pytest.approx(1021.703735 / 4)
    assert small["d"][0] == pytest.approx(-0.087115)
    with pytest.raises(ValueError):
        camera_info(RIG, "camera_pano_nn", 321)
    with pytest.raises(ValueError):
        resolve({"a": ("b", np.eye(4))})


def test_unsupported_frustum_and_alpha_are_masked():
    z = np.ones((8, 8)) * 10
    view = np.eye(4)
    nearby = np.eye(4)[None, :3]
    a = np.ones_like(z)
    a[1, 1] = 0.6
    mask = supported(view, np.eye(3), z, a, nearby, 0.75)
    assert mask.sum() == 47 and not mask[1, 1] and not mask[6:].any()
    reverse = view.copy()
    reverse[:3, :3] = np.diag([-1, 1, -1])
    assert not supported(reverse, np.eye(3), z, a, nearby, 0.75).any()
    view[:3, 3] = [3, 0, 0]
    assert not supported(view, np.eye(3), z, a, nearby, 0.75).any()


def test_side_scans_block_through_body():
    for key in LIDARS[1:]:
        mount = resolve(RIG["edges"])[key]
        direction = np.array([0, np.sign(mount[1, 3]), 0]) @ mount[:3, :3]
        np.testing.assert_array_equal(
            _visibility(mount, np.stack([direction, -direction])), [True, False]
        )
        rays = _rays(RIG["lasers"][key])
        assert rays.shape == (912, 16, 3)
        np.testing.assert_allclose(np.linalg.norm(rays, axis=-1), 1, atol=1e-6)
    assert CLOUD.itemsize == 22


def test_cast_uses_extrinsics_and_actor_mesh(demo_tile):
    pytest.importorskip("embreex")
    from watosim.drive import TileDrive

    sim = TileDrive(demo_tile, traffic="lead", start=38, mesh_lidar=True)
    state = sim.state()
    body = np.eye(4)
    body[:3, 3] = [state[k] for k in "xyz"]
    mount = resolve(RIG["edges"])["lidar_cc"]
    rays = _rays(RIG["lasers"]["lidar_cc"])
    baseline = cast(sim.lidar, mount, body, rays)
    current = cast(sim.lidar, mount, body, rays, state["actors"])
    assert (current < np.nan_to_num(baseline, nan=65)).sum() > 10


def test_mcap_roundtrip(demo_tile, tmp_path):
    pytest.importorskip("embreex")
    pytest.importorskip("torch")
    import torch

    from watosim.drive import TileDrive

    class Synthetic:
        def render(self, view, k, w, h):
            return torch.ones(h, w, 3), torch.ones(h, w, 1), torch.full((h, w), 10.0)

    sim = TileDrive(demo_tile, start=38)
    # The demo road uses its own local frame. Define the virtual capture poses
    # from the rig extrinsics and the test start, independent of the survey.
    capture = np.eye(4)
    capture[:3, 3] = [sim.state()[k] for k in "xyz"]
    mounts = resolve(RIG["edges"])
    support = {name: [(capture @ mounts[name])[:3].tolist()] for name in VIEWS}
    calibration = tmp_path / "rig.json"
    calibration.write_text(json.dumps(dict(RIG, support=support)))
    rig = EveRig(sim.lidar, Synthetic(), 160, calibration)
    assert set(rig.info) == set(VIEWS)
    bag = RosBag(str(tmp_path / "rig.mcap"))
    try:
        for i in range(2):
            state = sim.state()
            for row in rig.messages(state, i == 0):
                bag._append(SimpleNamespace(tick=sim.tick, time_ns=state["time_ns"]), *row)
            for _ in range(6):
                sim.control()
                sim.advance()
    finally:
        bag.close()
    metrics = inspect(tmp_path / "rig.mcap")
    assert metrics["frames"] == 2 and metrics["messages"] == 29
    assert metrics["duration_s"] == 0.1
    assert all(0 < v < 1 for v in metrics["mean_valid_fraction"].values())
