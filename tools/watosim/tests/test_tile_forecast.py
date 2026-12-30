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
"""CPU forecast alignment, causality, visibility, quality metrics and optional Torch parity."""

import json
import math

import numpy as np
import pytest

from watosim.tile_forecast import (
    COLS,
    ROWS,
    ForecastMetrics,
    Prediction,
    TileForecast,
    _capture,
    _infer,
    export,
)
from watosim.types import Pose, Scan

ORIGIN = Pose(0.0, 0.0, 0.0)


def _scan(i):
    return Scan(i * 100_000_000, np.array([[4.25, 4.25, -1.7, 1.0], [8.25, 8.25, 2.0, 1.0]]))


def test_heights_override_raw_z_and_occluded_cells_stay_unknown():
    # First point has negative local z but stands well above its local surface.
    hit, seen = _capture(_scan(0), ORIGIN, [0.45, 0.0]).align(ORIGIN)
    assert seen[22, 4] and not hit[22, 4]
    assert seen[26, 8] and hit[26, 8]
    assert not seen[30, 12] and not hit[34, 16]
    unknown, visible = _capture(_scan(0), ORIGIN, [np.nan, 0.0]).align(ORIGIN)
    assert not unknown.any() and not visible[26, 8] and not visible[30, 12]
    with pytest.raises(ValueError, match="residual"):
        _capture(_scan(0), ORIGIN, [0.0])


def test_translation_rotation_and_world_coordinates():
    anchor = Pose(2.0, 0.0, 0.0)
    prior = Scan(0, np.array([[2.25, -4.25, 0.3]]))
    hits, _ = _capture(prior, Pose(1.0, 1.0, math.pi / 2), [0.3]).align(anchor)
    assert hits.sum() == 1 and hits[24, 6]
    pred = Prediction(0, Pose(10.0, -2.0, math.pi / 2), hits.astype(float), hits, hits)
    assert pred.overlay() == {"time_ns": 0, "horizon": 0.4, "cells": [[6.75, 1.25, 1.0]]}


def test_stream_warmup_gaps_unknown_and_reset(forecast_tile):
    model = TileForecast(forecast_tile)

    def step(i):
        return model.update(_scan(i), ORIGIN, [0.6, 0])

    for i in range(4):
        assert step(i) is None and model.latest is None
    first = step(4)
    assert first["time_ns"] == 400_000_000 and first["horizon"] == 0.4
    json.dumps(first, allow_nan=False)
    scores = model.latest.scores
    assert scores.shape == (ROWS, COLS) and np.all((scores >= 0) & (scores <= 1))
    assert step(7) is None and model.latest is None
    assert step(0) is None
    assert step(2) is None
    assert step(4) == first
    np.testing.assert_array_equal(model.latest.scores, scores)
    assert model.update(Scan(600_000_000, np.empty((0, 4))), ORIGIN, []) is None
    assert model.latest is None


def test_overlay_caps_roadside_points_without_truncating_grid():
    scores = np.zeros((ROWS, COLS), np.float32)
    scores[:2, :] = 0.95
    scores[18, 8] = 0.55
    hits = scores > 0
    pred = Prediction(0, Pose(25.0, 2.0, 0.0), scores, hits, hits)
    view = pred.overlay()
    assert len(view["cells"]) == 128 and scores.sum() >= 128
    assert [29.25, 2.25, 0.55] in view["cells"]
    assert pred.path_distance([(25.0, 2.0), (50.0, 2.0)]) == 4.25
    assert pred.path_distance([(25.0, 2.0), (28.0, 2.0)]) is None


def test_metrics_use_future_visibility_and_align_to_original_pose():
    # At t+400 ms ego has moved diagonally by 1 m on each axis.
    future = Scan(400_000_000, np.array([[3.25, 3.25, 0.5]]))
    actor = {"x": 4.25, "y": 4.25, "length": 0.5, "width": 0.57, "yaw": 0.0, "vx": 0.0, "vy": 1.36}
    scores = np.zeros((ROWS, COLS))
    scores[26, 8] = 0.9
    scores[22, 4] = 0.8
    scores[30, 12] = 0.9  # Would be an FP but the future scan cannot see through the hit.
    pred = Prediction(
        0, ORIGIN, scores, np.zeros_like(scores, dtype=bool), np.ones_like(scores, dtype=bool)
    )
    metrics = ForecastMetrics()
    assert not metrics.update(None, future, ORIGIN, [0.5])
    assert not metrics.update(pred, _scan(3), ORIGIN, [0.5, 0])
    assert metrics.report()["all"]["model"]["brier"] is None
    assert metrics.update(pred, future, Pose(1.0, 1.0, 0.0), [0.5], moving=[actor])
    report = metrics.report()
    json.dumps(report, allow_nan=False)
    assert report["windows"] == 1
    result = report["all"]
    assert result["occupied"] == 1
    assert result["model"]["f1"] == pytest.approx(2 / 3)
    assert result["model"]["iou"] == 0.5
    assert result["model"]["brier"] == pytest.approx((0.1**2 + 0.8**2) / result["cells"])
    assert result["persistence"]["fn"] == 1
    assert report["moving"]["model"]["f1"] == 1
    assert report["static"]["model"]["fp"] == 1
    assert report["moving"]["cells"] + report["static"]["cells"] == result["cells"]


def test_invalid_model_is_rejected(forecast_tile, tmp_path):
    with np.load(forecast_tile / "forecast.npz", allow_pickle=False) as archive:
        bad = dict(archive)
    bad["cnn.0.bias"][0] = np.nan
    np.savez(tmp_path / "forecast.npz", **bad)
    with pytest.raises(ValueError, match="Invalid forecast parameter"):
        TileForecast(tmp_path)


def test_export_and_torch_equivalence_on_generated_examples(tmp_path):
    torch = pytest.importorskip("torch")
    from watosim.forecast import _dataset, _Forecast

    checkpoint = tmp_path / "forecast.pt"
    with torch.random.fork_rng(devices=[]):
        torch.manual_seed(42)
        net = _Forecast()
    torch.save(net.state_dict(), checkpoint)
    export(checkpoint, tmp_path / "forecast.npz")
    converted = TileForecast(tmp_path)
    for name, tensor in net.state_dict().items():
        np.testing.assert_array_equal(tensor.numpy(), converted._weights[name])
    net.eval()
    x, _ = _dataset(range(12, 16))
    with torch.inference_mode():
        reference = net(x).sigmoid().numpy()
    numpy_scores = np.stack([_infer(z, converted._weights) for z in x.numpy()])
    np.testing.assert_allclose(numpy_scores, reference, rtol=0, atol=1e-5)
    np.testing.assert_array_equal(numpy_scores >= 0.5, reference >= 0.5)


def test_demo_tile_first_returns_drive_forecast(forecast_tile):
    pytest.importorskip("embreex")
    from watosim.terrain import Terrain
    from watosim.tile_lidar import TileLidar

    ground = float(Terrain.load(forecast_tile / "terrain.npz").height(48.0, 0.0))
    lidar = TileLidar(forecast_tile, barrier=(48.0, 0.0, ground, 0.52, 2.45, 1.05))
    model = TileForecast(forecast_tile)
    for i in range(5):
        pose = Pose(27.0 + 0.7 * i, 0.0, 0.0)
        scan = lidar.capture(pose, i * 100_000_000)
        result = model.update(scan, pose, lidar.above_ground(pose, scan))
    assert result["cells"]
    distance = model.latest.path_distance([(pose.x, pose.y), (56.0, 0.0)])
    assert distance == pytest.approx(47.74 - pose.x, abs=1.0)


def test_mixed_traffic_shadow_does_not_change_actions(forecast_tile):
    pytest.importorskip("scipy")
    pytest.importorskip("embreex")
    from watosim.drive import TileDrive

    plain = TileDrive(forecast_tile, traffic="mixed", initial_speed=7.0)
    shadow = TileDrive(forecast_tile, traffic="mixed", initial_speed=7.0, forecast=True)
    for _ in range(60):
        assert shadow.control() == plain.control()
        shadow.advance()
        plain.advance()
    assert shadow.vehicle.pose == plain.vehicle.pose
    assert plain.state()["forecast"] is None
    assert shadow.state()["forecast"]["time_ns"] == 1_000_000_000
    report = shadow.metrics.report()
    assert report["windows"] == 3
    assert report["moving"]["occupied"] > 0
    shadow.reset()
    assert shadow.metrics.report()["windows"] == 0
    assert shadow.state()["forecast"] is None
