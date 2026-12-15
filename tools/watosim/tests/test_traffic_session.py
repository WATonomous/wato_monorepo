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
"""Check the interfaces shared by the driving UI and headless experiments."""

import json

import pytest

from watosim.play import step


@pytest.fixture
def sim(forecast_tile):
    pytest.importorskip("scipy")
    pytest.importorskip("embreex")
    from watosim.drive import TileDrive

    return TileDrive(forecast_tile, traffic="mixed", forecast=True)


def test_metrics_use_only_captured_lidar_frames(sim, tmp_path):
    from watosim.drive import record_drive

    report = record_drive(sim, tmp_path, 1.0)
    rows = list(map(json.loads, (tmp_path / "states.jsonl").read_text().splitlines()))
    assert len(rows) == 60 and report["scans"] == 10
    # First prediction from scans 0, 2, 4, scored at scans 8 and 9.
    assert rows[23]["forecast"] is None
    assert rows[24]["forecast"]["time_ns"] == rows[24]["time_ns"]
    assert report["forecast"]["windows"] == 2
    assert not report["contacts"] and len(rows[0]["actors"]) == 3


def test_switching_traffic_is_atomic_and_resets_forecast(sim):
    trace = []
    for _ in range(6):
        state = step(sim, {"ticks": 6}, trace)
    assert len(trace) == 36 and state["forecast"]
    with pytest.raises(ValueError):
        step(sim, {"reset": True, "traffic": "invalid"}, trace)
    assert sim.tick == 36 and len(trace) == 36
    start = step(sim, {"reset": True, "traffic": "crossing", "cloud": True}, trace)
    assert not trace and start["tick"] == 0 and start["forecast"] is None
    assert [a["id"] for a in start["actors"]] == ["walker"]
    assert start["traffic"] == "crossing" and start["cloud"]
    assert len(sim.frame().bodies) == 1
    assert step(sim, {"reset": True, "traffic": "off"})["actors"] == []
