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
"""Fast risk screening and paired regression checks."""

import gzip
import hashlib
import json

import numpy as np
import pytest

pytest.importorskip("scipy")

from watosim.types import Pose
from watosim.validation import Score, compare, generate, scan, screen, validate_suite


def test_nearest_return_and_yaw():
    p = Pose(0, 0, 0, 4.0)
    path = np.array([[0.0, 0.0], [32.0, 0.0]])
    car = {"x": 10.0, "y": 0.0, "yaw": 0.0, "length": 4.0, "width": 2.0}
    front = {**car, "x": 6.0, "yaw": np.pi / 2}
    assert scan(p, [car, front], path) == pytest.approx(5.0)
    assert scan(p, [front, car], path) == pytest.approx(5.0)
    assert scan(p, [car], path) == pytest.approx(8.0)
    assert scan(p, [{**car, "y": 3.5}], path) is None


def test_score_detects_contacts_red_rolling_and_deadlock():
    s = Score()
    red = {"phase": "red", "stop_x": 10}
    s.observe(Pose(7, 0, 0, 2.0), [], red, "yielding", 0, None, -3)
    s.observe(Pose(8, 0, 0, 1.0), [], red, "follow lane", 5, None, -4.0, ("wall",))
    assert s.issues == {"red_light", "contact", "rolling_yield"}
    assert s.peak == 4.0
    for _ in range(240):
        s.observe(Pose(10, 0, 0, 0.0), [], None, "follow lane", 7, None, 0.0)
    assert "deadlock" in s.issues


def test_detects_paired_regressions_and_refuses_different_seed():
    base = {**generate(10), "issues": []}
    collision = {**base, "issues": ["contact"]}
    assert compare([collision], [base]) == [10]
    assert compare([base], [collision]) == []
    with pytest.raises(ValueError):
        compare([base], [{**collision, "seed": 123}])


def test_previous_blind_crossing_fails_without_side_motion(demo_tile, monkeypatch):
    from watosim.gap_control import GapControl

    case = generate(90)
    fixed = screen(demo_tile, case)
    assert not fixed["issues"] and fixed["stops"] == 1
    monkeypatch.setattr(GapControl, "observe_sides", lambda *args: None)
    baseline = screen(demo_tile, case)
    assert baseline["issues"] == ["contact"]
    assert baseline["contact_s"] == pytest.approx(5.8)


def test_manifest_replay_and_baseline(demo_tile, tmp_path):
    options = {"tile": demo_tile, "count": 5, "seconds": 1.0, "workers": 1, "fast_only": True}
    source = tmp_path / "base"
    baseline = validate_suite(**options, out=source)
    content = (source / "cases.jsonl").read_bytes()
    assert hashlib.sha256(content).hexdigest() == baseline["manifest_sha256"]
    paired = validate_suite(**options, out=tmp_path / "next", baseline=source)
    assert paired["regressions"] == [] and paired["manifest_sha256"] == baseline["manifest_sha256"]
    single = tmp_path / "single"
    validate_suite(**options, out=single, replay=source, case_id=2)
    assert (single / "cases.jsonl").read_bytes().strip() == content.splitlines()[2]
    with pytest.raises(ValueError):
        validate_suite(**options, out=source)


def test_full_confirmation_and_trace(demo_tile, tmp_path):
    pytest.importorskip("embreex")
    summary = validate_suite(tile=demo_tile, out=tmp_path, count=1, workers=1, seconds=1.0)
    full = summary["confirmed"][0]
    with gzip.open(tmp_path / full["trace"], "rt") as stream:
        frames = [json.loads(line) for line in stream]
    assert len(frames) == 60 and full["ticks"] == 60
    assert sum("scan_sha256" in f for f in frames) == 10
    assert [f["tick"] for f in frames] == list(range(60))
