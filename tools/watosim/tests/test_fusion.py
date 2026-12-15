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
# ruff: noqa: E402
import numpy as np
import pytest

torch = pytest.importorskip("torch")
from watosim.fusion import (
    DT_NS,
    SHAPE,
    FusionObserver,
    Packet,
    VoxelForecast,
    encode,
    features,
    target,
)
from watosim.render import CameraRig
from watosim.runtime import Options, Simulator
from watosim.scenario import Scenario
from watosim.types import Pose, Scan


def packet(ns=0, offset=0.0):
    pose = Pose(offset, 0, 0, 4.0)
    scan = Scan(ns, np.array([[8.1 - offset, 0, -1.3, 1.0]], dtype=np.float32))
    return Packet(
        scan,
        pose,
        np.full((36, 64, 3), 128, np.uint8),
        np.array([[8.1 - offset, 0, 0.6, -4.0]], np.float32),
    )


def test_modalities_and_compensation():
    sample = packet()
    cal = CameraRig(width=64, height=36).calibration()
    data = encode(sample, sample.pose, cal)
    assert data.shape == (8, *SHAPE)
    assert data[0].sum() == data[5].sum() == data[6].sum() == 1
    np.testing.assert_allclose(data[2:5, 0, 18, 16], 128 / 255.0)
    assert np.max(np.abs(data[7])) < 1e-6
    # A static return is in the same voxel despite the change of observer pose.
    labels = target(sample, packet(DT_NS, 1.0))
    np.testing.assert_equal(labels[0], data[0])
    assert labels[2].sum() == 1 and not labels[3:].any()
    with pytest.raises(ValueError, match="consecutive"):
        features([sample] * 3, cal)


def test_causal_alignment_and_gap(tmp_path):
    torch.set_num_threads(1)
    weights = tmp_path / "fusion.pt"
    torch.save(VoxelForecast().state_dict(), weights)
    sim = Simulator(
        Scenario.load("crossing", duration=1.3, delay=2),
        Options(cameras=("front",), fps=5, size=(64, 36), dropout=(0.6, 0.7)),
    )
    observer = FusionObserver(weights, sim.rig, 37)
    steps = []
    for frame in sim.frames():
        data = observer.update(frame, sim.capture_pose)
        if "occupancy_4d" in data:
            assert data["occupancy_4d"].shape == (2, *SHAPE)
            assert data["flow_xyz"].shape == (2, 3, *SHAPE)
            assert np.isfinite(data["flow_xyz"]).all()
            steps.append(frame.tick)
    assert steps == [26, 74]
