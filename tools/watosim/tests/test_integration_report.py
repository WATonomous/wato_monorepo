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
"""Confirm the released dashboard matches the audited traces and rejects edits."""

import json
import runpy
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
BUILD = runpy.run_path(str(ROOT / "tools/integration_report.py"))


def test_survey_support_and_camera_distance_are_independent(tmp_path):
    # A section can overlap a previously covered segment or lack a video.
    stations = {
        "circuit_m": 100.0,
        "intervals_m": [[0, 15], [45, 60]],
        "station_fraction": 0.30,
        "station_span_m": 30,
        "camera_track_sum_m": 36,
        "windows": 3,
        "sections": [
            {"key": key, "camera_track_m": travel, "windows": [{"station_m": station}]}
            for key, travel, station in (
                ("main", 15, [0, 15]),
                ("new", 7, [5, 13]),
                ("west", 14, [45, 60]),
            )
        ],
    }
    path = tmp_path / "stations.json"
    path.write_text(json.dumps(stations))
    edit = {"fps": 30, "sections": [{"key": "west", "first_frame": 90}]}
    (tmp_path / "sections.json").write_text(json.dumps(edit))
    assert BUILD["survey_coverage"](tmp_path) == (stations, {"west": 3.0})
    stations["intervals_m"].append([5, 13])
    path.write_text(json.dumps(stations))
    with pytest.raises(ValueError, match="overlapping survey"):
        BUILD["survey_coverage"](tmp_path)


def test_survey_directions_distinguish_overlap_from_union(tmp_path):
    def measured(low, high, distance):
        return {
            "intervals_m": [[low, high]],
            "station_span_m": high - low,
            "station_fraction": (high - low) / 100,
            "camera_track_sum_m": distance,
            "windows": 1,
        }

    stations = {
        **measured(30, 90, 73),
        "circuit_m": 100,
        "windows": 2,
        "sections": [
            {
                "key": "main",
                "direction": 1,
                "camera_track_m": 32,
                "windows": [{"station_m": [30, 60]}],
            },
            {
                "key": "reverse",
                "direction": -1,
                "camera_track_m": 41,
                "windows": [{"station_m": [50, 90]}],
            },
        ],
        "by_direction": {"increasing": measured(30, 60, 32), "decreasing": measured(50, 90, 41)},
    }
    cut = {"key": "reverse", "first_frame": 30, "direction": -1}

    def run():
        (tmp_path / "stations.json").write_text(json.dumps(stations))
        (tmp_path / "sections.json").write_text(json.dumps({"fps": 30, "sections": [cut]}))
        return BUILD["survey_coverage"](tmp_path)

    assert run() == (stations, {"reverse": 1.0})
    cut["direction"] = 1
    with pytest.raises(ValueError, match="video direction"):
        run()
    cut["direction"] = -1
    stations["by_direction"]["decreasing"]["station_fraction"] = 0.3
    with pytest.raises(ValueError, match="Inconsistent"):
        run()
    del stations["by_direction"]
    with pytest.raises(ValueError, match="direction"):
        run()
