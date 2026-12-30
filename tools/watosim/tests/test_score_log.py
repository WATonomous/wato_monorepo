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
"""Verify the capture/delivery join and future-window scoring on a real MCAP."""

import numpy as np
import pytest

from watosim.cli import run
from watosim.runtime import Options
from watosim.scenario import Scenario

torch = pytest.importorskip("torch")
score_log = pytest.importorskip("watosim.score_log")


def test_recorded_forecast_pairs_only_measured_future_frames(tmp_path):
    checkpoint = tmp_path / "weights.pt"
    from watosim.forecast import _Forecast

    torch.save(_Forecast().state_dict(), checkpoint)
    folder = tmp_path / "episode"
    scene = Scenario.load("crossing", duration=1.0, delay=5)
    run(scene, Options(), folder, bag=True)
    path = folder / "sensors.mcap"
    samples = list(score_log.observations(path))
    assert len(samples) == 14
    first, pose = samples[0]
    assert first.time_ns == 0
    assert pose == scene.ego
    assert first.points.shape[1] == 4 and np.isfinite(first.points).all()
    metrics = score_log.evaluate(path, checkpoint)
    assert metrics["scans"] == 14 and metrics["predictions"] == 8
    assert metrics["evaluated_windows"] == 2
    assert metrics["observed_cells"] > 0


def test_missing_localization_and_short_logs(tmp_path):
    from watosim.forecast import _Forecast

    checkpoint = tmp_path / "weights.pt"
    torch.save(_Forecast().state_dict(), checkpoint)
    for local, error in [(False, "capture-time odometry"), (True, "No complete")]:
        folder = tmp_path / str(local)
        run(Scenario.load("empty", duration=0.2), Options(), folder, bag=True, own_tf=local)
        with pytest.raises(ValueError, match=error):
            score_log.evaluate(folder / "sensors.mcap", checkpoint)
