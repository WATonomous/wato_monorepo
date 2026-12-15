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
"""Cross-check survey statistics with synthetic overlapping recordings."""

import runpy
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
CHECKS = runpy.run_path(str(ROOT / "tools/qualify.py"))


def test_opposite_view_shares_stations_without_extending_union(tmp_path):
    # Two independent recordings overlap by 5 m and span 30 m in total.
    documents = {
        "ring-road/scenes.json": {
            "scenes": [{"path": "."}],
            "strips": [{"path": "back", "direction": -1}],
        },
        "ring-road/back/scenes.json": {"scenes": [{"path": "."}]},
    }
    prefix = "reports/extension/"
    (tmp_path / prefix).mkdir(parents=True)

    def model(key):
        return "ring-road/" + key + "scene.ply"

    def stats(lo, hi, travel, windows=1):
        return {
            "intervals_m": [[lo, hi]],
            "station_span_m": hi - lo,
            "station_fraction": (hi - lo) / 100,
            "camera_track_sum_m": travel,
            "windows": windows,
        }

    def section(key, sign, station, travel):
        return {
            "key": key,
            "direction": sign,
            "camera_track_m": travel,
            "frames": 2,
            "windows": [{"frames": 2, "station_m": station}],
        }

    stations = {
        "fps": 2,
        "circuit_m": 100,
        **stats(10, 40, 38, 2),
        "sections": [section("main", 1, [10, 30], 21), section("back", -1, [25, 40], 17)],
        "by_direction": {"increasing": stats(10, 30, 21), "decreasing": stats(25, 40, 17)},
    }
    documents[prefix + "stations.json"] = stations
    for key in ("drive", "sections"):
        (tmp_path / prefix / (key + ".mp4")).write_bytes(b"movie")
    movie = {
        "frames": 2,
        "decoded_frames": 2,
        "duration_s": 1,
        "fps": 2,
        "movie_bytes": 5,
        "movie_sha256": "movie",
    }
    forward = {
        **movie,
        "scene_frame_counts": [2],
        "camera_track_m": 21,
        "scene_sha256": [model("")],
    }
    backward = {**forward, "camera_track_m": 17, "scene_sha256": [model("back/")]}
    documents[prefix + "drive.json"] = documents[prefix + "motion.json"] = forward
    documents[prefix + "strip-motion.json"] = {"back": backward}
    clip = {"first_frame": 0, "key": "back", "direction": -1, "render": backward}
    documents[prefix + "sections.json"] = {**movie, "sections": [clip], "camera_track_sum_m": 17}
    training = {"path": "back", "sha256": model("back/"), "direction": -1}
    documents[prefix + "training.json"] = {"windows": [training]}

    def verify():
        return CHECKS["_observer"](
            tmp_path,
            {"length_m": 100},
            lambda key: documents[key].copy(),
            lambda name: "movie" if name.endswith(".mp4") else name,
        )

    _, limits = verify()
    assert "30.00 m of 100.00 m" in limits
    assert "5.00 m have views in both directions" in limits
    for item in (
        clip,
        training,
        stations["sections"][-1],
        documents["ring-road/scenes.json"]["strips"][0],
    ):
        item["direction"] = 1
        with pytest.raises(ValueError):
            verify()
        item["direction"] = -1
    stations["by_direction"]["decreasing"]["intervals_m"] = [[10, 25]]
    with pytest.raises(ValueError, match="decreasing"):
        verify()
