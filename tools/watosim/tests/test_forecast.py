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
"""CPU training and sensor-only alignment checks for the optional neural baseline."""

import json
import math

import numpy as np
import pytest

from watosim.types import Pose, Scan

torch = pytest.importorskip("torch")

forecast = pytest.importorskip("watosim.forecast")


def test_rays_stop_at_first_obstacle():
    # Two returns at 45 degrees. A ground ray behind the object must not mark
    # the occluded cell as free.
    scan = Scan(0, np.array([[4.25, 4.25, -0.5, 1], [8.25, 8.25, -1.9, 1]]))
    pose = Pose(0, 0, 0)
    hits, mask = forecast.lidar_bev(scan, pose, pose)
    assert mask[18 + 4, 4] and not hits[18 + 4, 4]
    assert mask[18 + 8, 8] and hits[18 + 8, 8]
    assert not mask[18 + 12, 12]
    assert not mask[18 - 4, 4]  # no beam at that bearing
    y = torch.from_numpy(np.stack([hits, mask])[None])
    pred = y[:, 0].bool()
    pred[0, 18 + 12, 12] = True
    assert forecast._score(pred, y) == {"tp": 1, "fp": 0, "fn": 0, "iou": 1.0}


def test_history_compensates_rotation_and_translation():
    before = Scan(0, np.array([[2.25, -4.25, -0.8, 1]]))
    now = Scan(400_000_000, np.array([[3.25, 3.25, -0.8, 1]]))
    anchor = Pose(2, 0, 0)
    old = forecast.lidar_bev(before, Pose(1, 1, math.pi / 2), anchor)
    new = forecast.lidar_bev(now, anchor, anchor)
    np.testing.assert_array_equal(old[0], new[0])
    assert old[0, 24, 6] == 1


def test_cpu_training_and_streaming_shadow(tmp_path):
    report = forecast.train(tmp_path, epochs=2, device="cpu")
    assert report == json.loads((tmp_path / "metrics.json").read_text())
    assert set(report["train_drives"]).isdisjoint(report["test_drives"])
    assert report["training_loss"][-1] < report["training_loss"][0]
    assert 0 < report["persistence"]["iou"] < 1
    assert 0 <= report["model"]["iou"] <= 1
    assert 0 < report["observed_test_cells"] < report["test_windows"] * 36 * 72
    shadow = forecast.ShadowForecast(tmp_path / "forecast.pt")
    log = forecast._drive(report["test_drives"][0])
    for obs in log[:2]:
        assert shadow.update(*obs) is None
    result = shadow.update(*log[2])
    assert result.shape == (36, 72)
    assert np.all((result >= 0) & (result <= 1))
    with torch.inference_mode():
        expected = shadow._model(torch.from_numpy(forecast._features(log[:3])[None]))
    np.testing.assert_allclose(result, expected[0].sigmoid().numpy(), atol=1e-6)
    assert shadow.update(*log[4]) is None  # gap
    assert shadow.update(*log[0]) is None  # replay reset

    from watosim.runtime import Simulator
    from watosim.scenario import Scenario

    sim = Simulator(Scenario.load("crossing", duration=0.6))
    live = forecast.ShadowForecast(tmp_path / "forecast.pt")
    valid = []
    for frame in sim.frames():
        if frame.scan is not None and live.update(frame.scan, sim.capture_pose) is not None:
            valid.append(frame.scan.time_ns)
    assert valid[0] == 400_000_000
