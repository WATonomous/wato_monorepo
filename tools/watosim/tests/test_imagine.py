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
"""Ring Road branch tensors, synchronization, optics, and independence from control."""

import json

import numpy as np
import pytest

from watosim.branch_data import HORIZONS, POLICIES, features, rollouts
from watosim.types import Pose


def _drive(branch_tile, **kw):
    pytest.importorskip("scipy")
    pytest.importorskip("embreex")
    pytest.importorskip("torch")
    from watosim.drive import TileDrive

    return TileDrive(branch_tile, start=45.0, initial_speed=5.0, traffic="reactive", **kw)


def test_camera_matches_renderer_and_measurements_are_aligned():
    pytest.importorskip("torch")
    from watosim.drive_render import camera_pose
    from watosim.imagine import calibration

    cal = calibration()
    pose = Pose(0.0, 0.0, 0.0)
    np.testing.assert_allclose(
        cal["T_body_from_camera"], camera_pose({"x": 0, "y": 0, "z": 0, "yaw": 0})
    )
    image = np.zeros((512, 640, 3), "u1")
    image[268, 323] = (255, 128, 0)
    xyz = np.array([[8.25, 0, 1.977]])
    radar = np.array([[8.25, 0, 0.6, 2.25]])
    packets = [(i * 200_000_000, pose, xyz, image, radar) for i in range(3)]
    obs = features(packets, cal)
    np.testing.assert_allclose(obs[-9:, 18, 16], [0, 0, 1, 1, 128 / 255, 0, 1, 1, 0.225], atol=1e-6)
    with pytest.raises(ValueError, match="5 Hz"):
        features(packets[::-1], cal)


def test_regardless_of_sensor_rate_only_matched_history_goes_to_model(
    branch_tile, tmp_path, monkeypatch
):
    sim = _drive(branch_tile, sensors={"camera_hz": 20, "lidar_hz": 5})
    from watosim import imagine
    from watosim.drive import record_drive

    rgb = np.empty((512, 640, 3), "u1")

    def render(sim):
        rgb.fill(sim.tick)
        return {"front": rgb}

    starts = []

    def spy(net, packets, calibration, steering):
        starts.append(sim.tick)
        assert [int(p[3][0, 0, 0]) for p in packets] == list(range(sim.tick - 24, sim.tick + 1, 12))
        for ns, pose, xyz, image, doppler in packets:
            assert ns == int(image[0, 0, 0]) * 10**9 // 60
            assert isinstance(pose, Pose)
            assert xyz.shape[1] == 3 and doppler.shape[1] == 4
            assert len(doppler) > 0
        assert steering == sim.vehicle.steering
        assert not np.shares_memory(packets[-1][2], sim.last_scan.points)
        z = sim.scan_heights
        np.testing.assert_allclose(packets[-1][2][:, 2], z[np.isfinite(z)], atol=1e-6)
        return np.zeros((4, 3, 3, 36, 72)), rollouts(sim.vehicle.pose.speed, steering)

    monkeypatch.setattr(imagine, "forecast", spy)
    report = record_drive(sim, tmp_path, 0.7, images=render, imagine=True)
    assert report["imagination"]["observations"] == 4
    assert starts == [24, 36]


def test_cli_socket_and_counterfactuals_leave_control_unchanged(branch_tile, tmp_path, monkeypatch):
    plain = _drive(branch_tile, sensors={"camera_hz": 5})
    from watosim import cli, drive_render
    from watosim.drive import record_drive

    def callback(sim):
        return {"front": np.full((512, 640, 3), 96, "u1")}

    monkeypatch.setattr(drive_render, "socket_camera", lambda sock: callback)
    out = tmp_path / "branch"
    args = cli.parser().parse_args(
        [
            "drive",
            str(branch_tile),
            "--socket",
            "test.sock",
            "--imagine",
            "--traffic",
            "reactive",
            "--camera-hz",
            "5",
            "--start",
            "45",
            "--initial-speed",
            "5",
            "--seconds",
            "0.7",
            "--out",
            str(out),
        ]
    )
    result = cli.execute(args)
    control = record_drive(plain, tmp_path / "control", 0.7)
    assert result["scan_sha256"] == control["scan_sha256"]
    assert (out / "states.jsonl").read_bytes() == (
        tmp_path / "control" / "states.jsonl"
    ).read_bytes()
    report = json.loads((out / "imagination.json").read_text())
    assert report["forecasts"] == 2 and report["branches"] == 8
    with np.load(out / "futures.npz", allow_pickle=False) as data:
        np.testing.assert_array_equal(data["time_ns"], [400_000_000, 600_000_000])
        np.testing.assert_array_equal(data["policies"], POLICIES)
        np.testing.assert_array_equal(data["horizons_s"], HORIZONS)
        p, u = data["scores"], data["relative_ego"]
        assert p.shape == (2, 4, 3, 3, 36, 72) and u.shape == (2, 4, 3, 6)
        assert ((p >= 0) & (p <= 1)).all()
        assert (u[:, 1, -1, 3] < u[:, 0, -1, 3]).all()
        assert (u[:, 2, -1, 1] > u[:, 3, -1, 1]).all()
        assert np.any(p[:, 0] != p[:, 1])
        diff = np.count_nonzero((p >= 0.5) != (p[:, :1] >= 0.5), axis=(3, 4, 5))
        np.testing.assert_array_equal(diff, [f["changed_vs_maintain"] for f in report["frames"]])


def test_warmup_preserves_empty_schema_and_rejects_malformed_sensor_data(branch_tile, tmp_path):
    sim = _drive(branch_tile)
    from watosim.drive import record_drive
    from watosim.imagine import BranchRecorder

    with pytest.raises(ValueError, match="roof camera"):
        record_drive(sim, tmp_path, 0.1, imagine=True)
    recorder = BranchRecorder(sim, 6)
    with pytest.raises(ValueError, match="640x512"):
        recorder.update(sim, {"front": np.empty((12, 12, 3), "u1")})
    image = {"front": np.zeros((512, 640, 3), "u1")}
    recorder.update(sim, image)
    with pytest.raises(ValueError, match="consecutive"):
        recorder.update(sim, image)
    sim.advance()
    with pytest.raises(ValueError, match="LiDAR"):
        recorder.update(sim, image)
    assert recorder.save(tmp_path)["forecasts"] == 0
    with np.load(tmp_path / "futures.npz", allow_pickle=False) as data:
        assert data["scores"].shape == (0, 4, 3, 3, 36, 72)
        assert data["relative_ego"].shape == (0, 4, 3, 6)
