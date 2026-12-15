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
"""Exercise the simulator-to-MCAP-to-Gaussian path without reading the truth trace."""

import json
from dataclasses import replace

import numpy as np
import pytest
from PIL import Image

from watosim.keyframes import extract
from watosim.reconstruct import reconstruct
from watosim.render import CameraRig
from watosim.ros import RosBag
from watosim.runtime import Options, Simulator
from watosim.scenario import Scenario
from watosim.sensing import HEIGHT
from watosim.splats import GaussianCloud
from watosim.types import Pose


def _record(path, *, estimate=True, drop=False):
    options = Options(
        cameras=("front", "rear_left"), fps=5, size=(80, 45), dropout=(0.0, 2.0) if drop else None
    )
    sim = Simulator(Scenario.load("empty", duration=0.25, delay=2), options)
    bag = RosBag(str(path), publish_estimate=estimate)
    scans = {}
    try:
        for frame in sim.frames():
            # An intentionally biased estimate identifies which pose and tick were used.
            frame = replace(frame, estimate=Pose(30 + frame.tick, 20.0, np.pi / 2))
            bag.write(frame)
            if frame.scan is not None:
                assert frame.time_ns > frame.scan.time_ns
                scans[frame.scan.time_ns] = frame.scan.points
    finally:
        bag.close()
    return scans


@pytest.mark.parametrize("view", ["front", "rear_left"])
def test_delayed_capture_and_reconstruction(tmp_path, view):
    path = tmp_path / "sensors.mcap"
    scans = _record(path)
    out = tmp_path / "pairs"
    manifest = extract(path, out, view)
    spec = json.loads(manifest.read_text())
    frames = spec["frames"]
    assert [f["time_ns"] for f in frames] == [0, 200_000_000]
    calibration = CameraRig(width=80, height=45).calibration(view)
    mount = np.array(calibration["T_body_from_camera"])
    lidar = np.eye(4)
    lidar[2, 3] = HEIGHT
    np.testing.assert_allclose(
        spec["T_camera_from_lidar"], np.linalg.inv(mount) @ lidar, atol=1e-10
    )
    for tick, f in zip((0, 12), frames, strict=True):
        pose = np.array([[0, -1, 0, 30 + tick], [1, 0, 0, 20], [0, 0, 1, 0], [0, 0, 0, 1.0]])
        np.testing.assert_allclose(f["K"], calibration["K"])
        np.testing.assert_allclose(f["T_world_from_camera"], pose @ mount, atol=1e-10)
        np.testing.assert_array_equal(np.load(out / f["lidar"]), scans[f["time_ns"]])
        with Image.open(out / f["rgb"]) as image:
            assert image.size == (80, 45) and image.format == "JPEG"
    ply = out / "scene.ply"
    count = reconstruct(manifest, ply, voxel=0.25)
    assert count == len(GaussianCloud.read(ply).means) > 0
    sparse = extract(path, tmp_path / "subset", view, stride=2)
    assert len(json.loads(sparse.read_text())["frames"]) == 1


@pytest.mark.parametrize(
    ("estimate", "drop", "reason"), [(False, False, "odometry"), (True, True, "No exact")]
)
def test_unmatched_sensor_streams_fail(tmp_path, estimate, drop, reason):
    path = tmp_path / "sensors.mcap"
    _record(path, estimate=estimate, drop=drop)
    with pytest.raises(ValueError, match=reason):
        extract(path, tmp_path / "out")
